#include "FastSearch.h"
#include "InputRepairBudget.h"
#include "TraceRouteForward.h"
#include "RouteDiagnostic.h"
#include "RouteHelpers.h"
#include "Device.h"
#include "Docking.h"
#include "InputRepairBudget.h"
#include "RouteTaskTiming.h"
#include "TraceRouteCommon.h"

#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <iterator>
#include <ostream>
#include <sstream>
#include <string>
#include <unordered_set>
#include <utility>

namespace pnr
{
namespace
{
constexpr int ROUTE_POS_SOURCE = 0;
constexpr int ROUTE_POS_TRANSIT = 1;
constexpr int ROUTE_POS_FORK = 2;

} // namespace

// A terminal landing does not need another SRC and may bypass a learned mark.
bool TraceRouteForward::isDeadend(fpga::Tile &tile, int src,
                                  fpga::Coord destination)
{
    if (src < 0 || !tile.cb.src_deadend.jump.testBit(src))
        return false;
    fpga::Device::JumpTargetCursor cursor;
    fpga::TileJumpTarget target;
    while (fpga::Device::current().nextJumpTarget(tile, src, cursor, target))
        if (target.tile && isDestinationRouteTile(*target.tile, destination))
            return false;
    return true;
}

// Moving checks the reached Tile's placement eligibility, not its angle hint.
// Fixed-endpoint tracing keeps the mapped destination exception.
bool TraceRouteForward::canFinishJump(fpga::Tile &tile, int src,
                                      fpga::Coord aim) const
{
    fpga::Device::JumpTargetCursor cursor;
    fpga::TileJumpTarget target;
    while (fpga::Device::current().nextJumpTarget(tile, src, cursor, target))
    {
        if (!target.tile)
            continue;
        if (docking->sink && docking->terminal_tiles.empty())
        {
            if (docking->canPlaceIn(*target.tile))
                return true;
        }

        else if (isDestinationRouteTile(*target.tile, aim))
            return true;
    }

    return false;
}

// Only the next Tile's complete SRC mask can establish forward exhaustion.
bool TraceRouteForward::markDeadend(fpga::Tile &tile, int src)
{
    if (src < 0 || tile.cb.src_deadend.jump.testBit(src))
        return false;
    fpga::Device::JumpTargetCursor cursor;
    fpga::TileJumpTarget target;
    bool reached = false;
    while (fpga::Device::current().nextJumpTarget(tile, src, cursor, target))
    {
        reached = true;
        if (!target.tile || !target.tile->cb_type)
            return false;
        target.tile->cb_type->ensureDerivedMasks();
        if (!target.tile->cb_type->local_by_local.values.empty())
            return false; // A dedicated LOCAL link can leave without a SRC.
        const NodeMask eligible = target.tile->cb_type->valid_src_nodes;
        // Only persistent marks can prove a persistent failure. Occupancy,
        // including this prefix's leases, may be released or preempted.
        if ((eligible & ~target.tile->cb.src_deadend.jump) != NodeMask{})
            return false;
    }

    if (!reached)
        return false;
    tile.cb.src_deadend.jump.setBit(src);
    return true;
}

// Failure replay can read the marks that were visible to the original walk.
bool TraceRouteForward::markedForTransit(fpga::Tile &tile, int src) const
{
    if (!tile.cb.src_deadend.jump.testBit(src))
        return false;
    const auto *replay = diagnostic ? diagnostic->deadend_replay : nullptr;
    return !replay || !replay->replaying ||
           !replay->learned.contains({&tile, fpga::CB_NODE_SRC, src});
}

// Report a newly learned mark without deriving it from failed placement probes.
void TraceRouteForward::recordDeadend(fpga::Tile &tile, int src, size_t depth,
                                      size_t cursor)
{
    auto *replay = diagnostic ? diagnostic->deadend_replay : nullptr;
    if (replay && replay->replaying)
        return;
    if (markDeadend(tile, src))
    {
        if (replay)
            replay->learned.insert({&tile, fpga::CB_NODE_SRC, src});
        ++failed_states;
        if (std::getenv("SCALEPNR_DEBUG_FORWARD_DEADEND"))
            std::fprintf(
                stderr,
                "FORWARD_DEADEND tile=(%d,%d) src=%d depth=%zu cursor=%zu\n",
                tile.coord.x, tile.coord.y, src, depth, cursor);
    }

}

// Record the deepest exhausted hop for failure reporting.
// Used by the forward trace when a crossbar has no remaining continuation.
void TraceRouteForward::rememberExhaustion(fpga::Coord coord,
                                           fpga::CBNodeNameType type,
                                           int node, size_t depth)
{
    if (!budget_exhausted && depth > exhausted_hop.depth)
        exhausted_hop = {coord, type, node, depth};
}

// Run one angle-led trace from the start of a Tile/CB.
// Used by Basic, Fanouts, and Destination Moving.
bool TraceRouteForward::run(fpga::Tile *tile, fpga::CBNodeNameType type,
                            int node, fpga::Coord aim, size_t prefix_size)
{
    assert(docking);
    success = cancelled = budget_exhausted = false;
    expanded = edge_checks = failed_states = failure_cache_hits = 0;
    tile_visit_rejects = snapshot_lookup_checks = 0;
    root_tried = {};
    partial_landing = {-1, -1};
    partial_dst = -1;
    partial_distance = std::numeric_limits<size_t>::max();
    exhausted_hop = {};
    if (partial_prefix)
        partial_prefix->clear();
    fragments.clear();
    size_t queued = 0;
    if (diagnostic)
        diagnostic->begin_anchor(tile, type, node, prefix_size);
    if (!tile || !tile->cb_type || node < 0 || node >= CB_MAX_NODES ||
        (type == fpga::CB_NODE_DST && prefix_size == 0 &&
         !tile->cb.dst_busy.jump.testBit(node)))
        return false;

    next(aim, queued, *tile, node, type, -1, 1, 1);
    if (diagnostic)
        diagnostic->finish_anchor(queued, *this);
    return success;
}


// Search one CB hop recursively and resume its cursor after a failed child.
// Used by the forward trace's root and each resolved next hop.
bool TraceRouteForward::next(fpga::Coord aim,
                             size_t &queued, fpga::Tile &tile, int arrival,
                             fpga::CBNodeNameType type, long long parent,
                             size_t depth, size_t same_tile_depth,
                             bool terminal_only)
{
    if (expansions_used >= max_expansions ||
        (max_hops != std::numeric_limits<size_t>::max() &&
         !InputRepairBudget::expand()))
    {
        cancelled = budget_exhausted = true;
        return false;
    }

    ++expansions_used;
    const size_t cursor = queued++;
    const bool root = depth == 1;
    const bool fork = root && type == fpga::CB_NODE_DST &&
                      tile.cb.dst_busy.jump.testBit(arrival);
    if (!root && node_mask(tile, type).testBit(arrival))
        return false;
    if (!tile.cb_type)
        return false;
    tile.cb_type->ensureDerivedMasks();
    ++expanded;
    countRouteSearchExpansion(engine);
    RouteDiagnostic::PathScope diagnostic_scope{diagnostic, tile, type,
                                                       arrival, cursor};
    if (diagnostic)
    {
        diagnostic->attach_deadline_stream();
        diagnostic->enter(tile, type, arrival, aim, cursor, parent, depth,
                          same_tile_depth, *this);
        diagnostic->state(cursor, parent, tile, type, arrival);
    }

    // Docking owns terminal enumeration; this call owns only one Tile hop.
    if (diagnostic &&
        ((type == fpga::CB_NODE_DST && docking->canProbeSink(tile)) ||
         (type == fpga::CB_NODE_LOCAL && docking->hasLocalTerminal() &&
          !tile.cb.local_busy.local.testBit(arrival))))
        diagnostic->before_probe(type, docking->hasLocalTerminal());
    if (docking->appendTerminal(tile, type, arrival,
                                fork, terminal_only,
                                fragments))
    {
        success = true;
        if (diagnostic)
            diagnostic->grounded(cursor, type == fpga::CB_NODE_LOCAL);
        return true;
    }

    // Use immediate bounded Grounding at the driver LOCAL and when Fanout
    // reaches the sink's window. Basic transit first tries its fast exits.
    const bool tried_early_grounding = (root && type == fpga::CB_NODE_LOCAL) ||
                                      try_grounding_before_exit;
    if (tried_early_grounding &&
        finishApproach(tile, type, arrival, terminal_only, cursor))
        return true;

    if (!docking->canContinueIn(tile))
    {
        rememberExhaustion(tile.coord, type, arrival, depth);
        return false;
    }
    if (type == fpga::CB_NODE_LOCAL &&
        docking->blocksReservedTransit(tile, arrival, root))
        return false;
    if (depth > max_hops)
    {
        if (!tried_early_grounding &&
            finishApproach(tile, type, arrival, terminal_only, cursor))
            return true;
        if (partial_prefix && type == fpga::CB_NODE_DST &&
            !fragments.empty() && fragments.back().from != tile.coord)
        {
            const size_t distance = std::max(std::abs(aim.x - tile.coord.x),
                                             std::abs(aim.y - tile.coord.y));
            if (distance < partial_distance)
            {
                *partial_prefix = fragments;
                partial_landing = tile.coord;
                partial_dst = arrival;
                partial_distance = distance;
            }

        }

        return false;
    }

    const auto masks = forwardSearchMasks(*tile.cb_type, type, arrival);
    ForwardHopCursor hop{.reachable = &masks.sources};
    fpga::Device::JumpTargetCursor landings;
    int src = -1;
    static const NodeMask empty_mask;
    const fpga::Coord angle =
        aim.x >= 0 && aim.y >= 0 ? aim - tile.coord : fpga::Coord{0, 0};

    // This single cursor tries physical exits; recursion starts only after a
    // resolved SRC-to-DST jump into the next Tile/CB.
    while (!budget_exhausted)
    {
        if (src < 0)
        {
            if (diagnostic && !hop.exits.initialized)
                diagnostic->busy_exits(
                    cursor, tile, hop.reachable ? *hop.reachable : empty_mask,
                    hop.bridge.type == fpga::CB_NODE_JOINT ? hop.bridge.node : -1,
                    *this);
            const auto choice = pnr::fastSearch(
                *tile.cb_type, angle, type, arrival, masks, hop, tile.cb,
                tile.pin_state.leased_nodes, docking->hasLocalTerminal(),
                root ? root_exclusions : empty_mask);
            if (choice.node < 0)
            {
                if (tryFullInternal(aim, queued, tile, type, arrival, cursor,
                                    depth, same_tile_depth, terminal_only) ||
                    (!tried_early_grounding &&
                     finishApproach(tile, type, arrival, terminal_only, cursor)))
                    return true;
                rememberExhaustion(tile.coord, type, arrival, depth);
                return false;
            }

            if (choice.type == fpga::CB_NODE_LOCAL)
            {
                if (tryLocalTerminal(tile, type, arrival, choice.node,
                                     terminal_only, cursor))
                    return true;
                if (tile.pin_state.leased_nodes.testBit(choice.node) ||
                    inputLocalReserved(tile, choice.node))
                    hop.reachable = nullptr;
                continue;
            }

            if (choice.type == fpga::CB_NODE_JOINT)
                continue;
            src = choice.node;
            if (markedForTransit(tile, src) &&
                !canFinishJump(tile, src, aim))
            {
                ++failure_cache_hits;
                src = -1;
                continue;
            }

            landings = {};
            if (root)
                root_tried.setBit(src);
            ++edge_checks;
            if (diagnostic)
                diagnostic->edge(
                    cursor, tile, src,
                    hop.bridge.type == fpga::CB_NODE_JOINT ? hop.bridge.node : -1,
                    -1, true);
        }

        fpga::TileJumpTarget target;
        if (!fpga::Device::current().nextJumpTarget(tile, src, landings,
                                                    target))
        {
            recordDeadend(tile, src, depth, cursor);
            src = -1;
            continue;
        }

        const bool marked = markedForTransit(tile, src);
        if ((terminal_only && target.tile != &tile) ||
            (marked && (docking->sink && docking->terminal_tiles.empty()
                            ? !docking->canPlaceIn(*target.tile)
                            : !isDestinationRouteTile(*target.tile, aim))))
            continue;
        if (diagnostic)
            diagnostic->target(cursor, src, target);
        if (target.tile->cb.dst_busy.jump.testBit(target.dst_node))
        {
            blocked(*target.tile, "forward_target_lease",
                    {{fpga::CB_NODE_DST, target.dst_node}});
            docking->recordBlockedArrival(*target.tile, target.dst_node);
            continue;
        }

        if (type == fpga::CB_NODE_DST && target.tile == &tile &&
            target.dst_node == arrival)
            continue;
        const int local = hop.bridge.type == fpga::CB_NODE_LOCAL
                              ? hop.bridge.node : -1;
        const int joint = hop.bridge.type == fpga::CB_NODE_JOINT
                              ? hop.bridge.node : -1;
        const bool use_local = local >= 0;
        const bool use_joint = joint >= 0;
        const size_t path_begin = fragments.size();
        LeaseScope leases{tile, diagnostic, *this};
        leases.lease(tile.cb.src_busy.jump, src);
        if (!root || type == fpga::CB_NODE_DST)
            leases.lease(node_mask(tile, type), arrival);
        if (use_joint)
            leases.lease(tile.cb.joint_busy.jump, joint);
        if (use_local)
            leases.lease(tile.cb.local_busy.local, local);
        if (use_local)
        {
            append_arc(fragments, tile.coord, type, arrival, tile.coord,
                       fpga::CB_NODE_LOCAL, local);
            if (root && type == fpga::CB_NODE_DST && !fork)
                fragments.back().owns_from = true;
            append_arc(fragments, tile.coord, fpga::CB_NODE_LOCAL, local,
                       tile.coord, fpga::CB_NODE_SRC, src);
            append_arc(fragments, tile.coord, fpga::CB_NODE_SRC, src,
                       target.tile->coord, fpga::CB_NODE_DST, target.dst_node);
        }

        else if (type == fpga::CB_NODE_SRC)
            append_arc(fragments, tile.coord, type, arrival, target.tile->coord,
                       fpga::CB_NODE_DST, target.dst_node);
        else if (type == fpga::CB_NODE_JOINT)
        {
            if (use_joint)
                append_arc(fragments, tile.coord, type, arrival, tile.coord,
                           type, joint);
            append_arc(fragments, tile.coord, type, use_joint ? joint : arrival,
                       tile.coord, fpga::CB_NODE_SRC, src);
            append_arc(fragments, tile.coord, fpga::CB_NODE_SRC, src,
                       target.tile->coord, fpga::CB_NODE_DST, target.dst_node);
        }

        else
        {
            fpga::Wire wire;
            wire.from = tile.coord;
            wire.to = target.tile->coord;
            wire.local = arrival;
            wire.jump = src;
            wire.dst = target.dst_node;
            wire.route_jump = target.jump_node;
            wire.joint = use_joint ? joint : -1;
            wire.pos = fork ? ROUTE_POS_FORK
                       : root && type == fpga::CB_NODE_LOCAL ? ROUTE_POS_SOURCE
                                                           : ROUTE_POS_TRANSIT;
            wire.owns_dst = !fork;
            if (const auto *name = tile.cb_type->nodeName(type, arrival))
                wire.from_wire_name = *name;
            wire.src_wire_name =
                srcWireName(tile, type, arrival, src, wire.joint,
                            std::string(wire.from_wire_name));
            wire.dst_wire_name = target.dst_wire;
            fragments.push_back(wire);
        }

        if (diagnostic)
        {
            diagnostic->descend(cursor, queued);
            diagnostic->jump(aim, tile, *target.tile, cursor, src, 0, depth);
        }

        if (next(aim, queued, *target.tile, target.dst_node,
                 fpga::CB_NODE_DST, cursor, depth + 1,
                 target.tile == &tile ? same_tile_depth + 1 : 1,
                 terminal_only || marked))
            return true;
        fragments.resize(path_begin);
    }

    return false;
}

// Use the caller's bounded Grounding only after the fast choices at this hop.
bool TraceRouteForward::finishApproach(fpga::Tile &tile,
                                       fpga::CBNodeNameType type, int node,
                                       bool terminal_only, size_t cursor)
{
    if (!docking->approach || terminal_only || budget_exhausted ||
        !docking->approach(tile, type, node, fragments))
        return false;
    success = true;
    if (diagnostic)
        diagnostic->grounded(cursor, type == fpga::CB_NODE_LOCAL);
    return true;
}

// Preserve only the bits and diagnostic Tile snapshots touched by one
// Docking-supplied internal path.
void TraceRouteForward::InternalLeaseScope::lease(
    fpga::Tile &tile, fpga::CBNodeNameType type, int node)
{
    if (trace.diagnostic)
        if (trace.diagnostic->remember(tile, trace))
            remembered.push_back(&tile);
    NodeMask &mask = trace.node_mask(tile, type);
    bits.push_back({&mask, node, mask.testBit(node)});
    mask.setBit(node);
}

TraceRouteForward::InternalLeaseScope::~InternalLeaseScope()
{
    for (auto bit = bits.rbegin(); bit != bits.rend(); ++bit)
    {
        if (bit->was_set)
            bit->mask->setBit(bit->node);
        else
            bit->mask->clearBit(bit->node);
    }
    if (trace.diagnostic)
        for (auto tile = remembered.rbegin(); tile != remembered.rend(); ++tile)
            trace.diagnostic->forget(**tile, true);
}

bool TraceRouteForward::InternalPathAttempt::operator()(
    const std::vector<DockingForwardNode> &path)
{
    return trace.tryInternalPath(*this, path);
}

// Hand long internal chains to Docking without adding a LOCAL/JOINT frame to
// the angle-guided recursion.
bool TraceRouteForward::tryFullInternal(
    fpga::Coord aim, size_t &queued,
    fpga::Tile &tile, fpga::CBNodeNameType type, int arrival, size_t cursor,
    size_t depth, size_t same_tile_depth, bool terminal_only)
{
    InternalPathAttempt attempt{*this, aim, queued, cursor, depth,
                                same_tile_depth, terminal_only};
    bool limited = false;
    const bool found = docking->searchForwardInternal(
        tile, type, arrival, std::ref(attempt), limited);
    // This limit belongs to one Docking search. Earlier Tile frames still
    // own untried angle exits and can continue within the trace's budget.
    if (limited && diagnostic && diagnostic->decisions)
        *diagnostic->decisions << "FORWARD_DOCKING_LIMIT state=" << cursor
                               << " tile=(" << tile.coord.x << ','
                               << tile.coord.y << ")\n";
    return found;
}

// Materialize one full-search path and recurse only after its physical jump.
bool TraceRouteForward::tryInternalPath(
    const InternalPathAttempt &attempt,
    const std::vector<DockingForwardNode> &path)
{
    if (path.size() < 2)
        return false;
    const DockingForwardNode &end = path.back();
    if (!end.tile || budget_exhausted)
        return false;

    const size_t path_begin = fragments.size();
    const DockingForwardNode &start = path.front();
    if (attempt.depth == 1 && end.type == fpga::CB_NODE_SRC &&
        root_exclusions.testBit(end.node))
        return false;
    const bool root_dst = attempt.depth == 1 && start.type == fpga::CB_NODE_DST;
    const bool fork = root_dst && start.tile->cb.dst_busy.jump.testBit(start.node);
    const bool remote_landing = start.tile != end.tile;
    if (remote_landing && attempt.terminal_only)
        return false;
    const bool short_joint_path =
        end.type == fpga::CB_NODE_SRC && path.size() == 4 &&
        (start.type == fpga::CB_NODE_DST || start.type == fpga::CB_NODE_LOCAL) &&
        start.tile == end.tile && path[1].tile == end.tile &&
        path[2].tile == end.tile && path[1].type == fpga::CB_NODE_JOINT &&
        path[2].type == fpga::CB_NODE_JOINT;
    InternalLeaseScope leases{*this, path.size()};
    const size_t lease_count =
        remote_landing || end.type == fpga::CB_NODE_LOCAL ? path.size() - 1
                                                         : path.size();
    for (size_t index = 0; index < lease_count; ++index)
        leases.lease(*path[index].tile, path[index].type, path[index].node);
    if (!short_joint_path)
        for (size_t index = 1; index < path.size(); ++index)
            append_arc(fragments, path[index - 1].tile->coord,
                       path[index - 1].type, path[index - 1].node,
                       path[index].tile->coord, path[index].type,
                       path[index].node);
    if (!short_joint_path && root_dst && !fork)
        fragments[path_begin].owns_from = true;
    const size_t jump_begin = fragments.size();

    if (remote_landing)
    {
        if (diagnostic)
            diagnostic->descend(attempt.cursor, attempt.queued);
        if (next(attempt.aim, attempt.queued, *end.tile,
                 end.node, end.type, attempt.cursor, attempt.depth + 1, 1))
            return true;
        fragments.resize(path_begin);
        return false;
    }

    if (end.type == fpga::CB_NODE_LOCAL)
    {
        if (diagnostic && !end.tile->cb.local_busy.local.testBit(end.node))
            diagnostic->before_probe(fpga::CB_NODE_LOCAL, true);
        if (docking->appendTerminal(*end.tile, end.type, end.node, false,
                                    attempt.terminal_only, fragments))
        {
            success = true;
            if (diagnostic)
                diagnostic->grounded(attempt.cursor, true);
            return true;
        }
        fragments.resize(path_begin);
        return false;
    }

    if (markedForTransit(*end.tile, end.node) &&
        !canFinishJump(*end.tile, end.node, attempt.aim))
    {
        fragments.resize(path_begin);
        return false;
    }

    ++edge_checks;
    fpga::Device::JumpTargetCursor landings;
    fpga::TileJumpTarget target;
    while (!budget_exhausted && fpga::Device::current().nextJumpTarget(
        *end.tile, end.node, landings, target))
    {
        if (!target.tile)
            continue;
        const bool marked = markedForTransit(*end.tile, end.node);
        if ((attempt.terminal_only && target.tile != end.tile) ||
            (marked && (docking->sink && docking->terminal_tiles.empty()
                            ? !docking->canPlaceIn(*target.tile)
                            : !isDestinationRouteTile(*target.tile, attempt.aim))))
            continue;
        if (diagnostic)
            diagnostic->target(attempt.cursor, end.node, target);
        if (target.tile->cb.dst_busy.jump.testBit(target.dst_node))
        {
            blocked(*target.tile, "forward_target_lease",
                    {{fpga::CB_NODE_DST, target.dst_node}});
            docking->recordBlockedArrival(*target.tile, target.dst_node);
            continue;
        }
        if (target.tile == path.front().tile &&
            path.front().type == fpga::CB_NODE_DST &&
            target.dst_node == path.front().node)
            continue;

        if (short_joint_path)
        {
            const bool root = attempt.depth == 1;
            fpga::Wire wire;
            wire.from = start.tile->coord;
            wire.to = target.tile->coord;
            wire.local = start.node;
            wire.jump = end.node;
            wire.dst = target.dst_node;
            wire.route_jump = target.jump_node;
            wire.joint = path[2].node;
            wire.joint2 = path[1].node;
            wire.pos = fork ? ROUTE_POS_FORK
                       : root && start.type == fpga::CB_NODE_LOCAL ? ROUTE_POS_SOURCE
                                                                 : ROUTE_POS_TRANSIT;
            wire.owns_dst = !fork;
            if (const auto *name = start.tile->cb_type->nodeName(start.type,
                                                                start.node))
                wire.from_wire_name = *name;
            wire.src_wire_name = srcWireName(
                *start.tile, start.type, start.node, end.node, wire.joint,
                std::string(wire.from_wire_name));
            wire.dst_wire_name = target.dst_wire;
            fragments.push_back(wire);
        }

        else
            append_arc(fragments, end.tile->coord, fpga::CB_NODE_SRC,
                       end.node, target.tile->coord, fpga::CB_NODE_DST,
                       target.dst_node);
        if (diagnostic)
        {
            diagnostic->descend(attempt.cursor, attempt.queued);
            diagnostic->jump(attempt.aim, *end.tile, *target.tile,
                             attempt.cursor, end.node, 0, attempt.depth);
        }
        if (next(attempt.aim, attempt.queued, *target.tile,
                 target.dst_node, fpga::CB_NODE_DST, attempt.cursor,
                 attempt.depth + 1,
                 target.tile == path.front().tile
                     ? attempt.same_tile_depth + 1
                     : 1,
                 attempt.terminal_only || marked))
            return true;
        fragments.resize(jump_begin);
    }

    recordDeadend(*end.tile, end.node, attempt.depth, attempt.cursor);
    fragments.resize(path_begin);
    return false;
}

// Try this one LOCAL as an endpoint, leaving combinatorial completion to
// Docking.
bool TraceRouteForward::tryLocalTerminal(fpga::Tile &tile,
                                         fpga::CBNodeNameType arrival_type,
                                         int arrival, int local,
                                         bool terminal_only, size_t cursor)
{
    if (!docking->hasLocalTerminal())
        return false;
    const size_t path_begin = fragments.size();
    LeaseScope leases{tile, diagnostic, *this};
    const bool owns_arrival = cursor == 0 && arrival_type == fpga::CB_NODE_DST &&
                              !tile.cb.dst_busy.jump.testBit(arrival);
    leases.lease(node_mask(tile, arrival_type), arrival);
    append_arc(fragments, tile.coord, arrival_type, arrival, tile.coord,
               fpga::CB_NODE_LOCAL, local);
    fragments.back().owns_from = owns_arrival;
    if (diagnostic && !tile.cb.local_busy.local.testBit(local))
        diagnostic->before_probe(fpga::CB_NODE_LOCAL, true);
    if (docking->appendTerminal(tile, fpga::CB_NODE_LOCAL, local, false,
                                terminal_only, fragments))
    {
        success = true;
        if (diagnostic)
            diagnostic->grounded(cursor, true);
        return true;
    }

    fragments.resize(path_begin);
    return false;
}

// Forward blockers to the optional log without changing the search proof.
void TraceRouteForward::blocked(
    fpga::Tile &tile, const char *reason,
    std::initializer_list<std::pair<fpga::CBNodeNameType, int>> nodes)
{
    if (diagnostic)
        diagnostic->blocker(tile, reason, nodes, *this);
}

// Try source-connected anchors until one forward trace completes.
TraceRouteForward
routeForwardToPlacement(const RouteStartNodes &starts,
                        const Docking &docking, size_t max_expansions,
                        std::ostream *decisions,
                        const RouteDiagnostic::Observer &observe,
                        fpga::Coord aim, std::ostream *audit,
                        RouteDiagnostic::DeadendReplay *deadend_replay,
                        const std::function<size_t(size_t)> &prefix_size,
                        RouteSearchEngine engine)
{
    TraceRouteForward trace;
    trace.docking = &docking;
    trace.engine = engine;
    trace.max_expansions =
        max_expansions ? max_expansions : trace.max_expansions;
    RouteDiagnostic diagnostic;
    diagnostic.decisions = decisions;
    diagnostic.audit = audit;
    diagnostic.deadend_replay = deadend_replay;
    diagnostic.observer = observe ? &observe : nullptr;
    trace.diagnostic = &diagnostic;
    size_t total_expanded = 0;
    size_t total_edge_checks = 0;
    size_t total_failed_states = 0;
    size_t total_failure_cache_hits = 0;
    size_t total_tile_visit_rejects = 0;
    size_t total_snapshot_lookup_checks = 0;
    // Each candidate starts one atomic forward trace for this connection.
    for (size_t i = 0; i < starts.size(); ++i)
    {
        diagnostic.attempt(i);
        const auto [tile, node, type] = starts[i];
        trace.run(tile, type, node, aim, prefix_size ? prefix_size(i) : 0);
        trace.anchor = i;
        total_expanded += trace.expanded;
        total_edge_checks += trace.edge_checks;
        total_failed_states += trace.failed_states;
        total_failure_cache_hits += trace.failure_cache_hits;
        total_tile_visit_rejects += trace.tile_visit_rejects;
        total_snapshot_lookup_checks += trace.snapshot_lookup_checks;
        if (trace.success || trace.budget_exhausted)
            break;
    }

    trace.expanded = total_expanded;
    trace.edge_checks = total_edge_checks;
    trace.failed_states = total_failed_states;
    trace.failure_cache_hits = total_failure_cache_hits;
    trace.tile_visit_rejects = total_tile_visit_rejects;
    trace.snapshot_lookup_checks = total_snapshot_lookup_checks;
    trace.docking = nullptr;
    trace.diagnostic = nullptr;
    return trace;
}

} // namespace pnr

// Share angle-ranked candidate selection with Basic and Fanouts routing.
void pnr::TraceRouteForward::candidates(fpga::CBType &type,
                                        fpga::CBNodeNameType from_type,
                                        int from_node, fpga::Coord angle,
                                        const NodeMask &allowed,
                                        std::vector<uint16_t> &active,
                                        std::vector<uint16_t> &unresolved)
{
    active.clear();
    unresolved.clear();
    FastSearchCursor cursor;
    for (int src; (src = fastSearch(type, angle, cursor, allowed)) >= 0;)
    {
        if (src >= CB_MAX_NODES || type.dst_by_src.get(src).empty())
            unresolved.push_back(static_cast<uint16_t>(src));
        else
            active.push_back(static_cast<uint16_t>(src));
    }

    RouteDiagnostic::audit_candidates(type, from_type, from_node, angle,
                                             allowed, active, unresolved);
}
