#include "TraceRouteBackward.h"
#include "FastSearch.h"
#include "RouteDiagnostic.h"
#include "Device.h"
#include "RouteEndpoints.h"
#include "InputRepairBudget.h"
#include "RoutePreemption.h"
#include "RouteSearchBudget.h"
#include "RouteTaskTiming.h"
#include "RouteTileVisit.h"
#include "TraceRouteCommon.h"

#include <absl/container/flat_hash_set.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <iterator>
#include <ostream>
#include <sstream>
#include <string>
#include <tuple>
#include <unordered_set>
#include <utility>

namespace pnr
{

struct FixedTakeoffReachability
{
    absl::flat_hash_set<std::pair<fpga::Tile *, int>> landings;
    bool complete = false;
};

namespace
{
constexpr int ROUTE_POS_TRANSIT = 1;
FixedTakeoffReachability fixedTakeoffReachability(const FixedDriverTakeoff &driver, const RouteEndpoints &docking)
{
    using namespace fpga;
    FixedTakeoffReachability proof;
    if (!driver.tile || !driver.tile->cb_type)
        return proof;

    constexpr size_t allowance = route_detail::full_search_states_per_hop * searchHopLimit(ROUTE_DIAGNOSTIC_RADIUS);
    absl::flat_hash_set<std::tuple<Tile *, CBNodeNameType, int>> visited;
    std::vector<BackwardTerminalNode> pending;
    const auto &device = Device::current();
    RouteSearchBudget budget{"fixedTakeoffReachability"};
    RouteSearchBudget::enterSearch(&budget);
    // Later reverse hops can only add leases to this projected state.
    // A busy DST is still a possible exact join, so mark it before checking transit.
    const auto queue = [&](Tile &tile, CBNodeNameType type, int node, bool root = false)
    {
        if (!tile.cb_type || node < 0 || node >= CB_MAX_NODES ||
            !withinSearchWindow(tile.coord, driver.tile->coord, ROUTE_DIAGNOSTIC_RADIUS))
            return;
        if (type == CB_NODE_DST)
            proof.landings.emplace(&tile, node);
        if ((type == CB_NODE_LOCAL && tile.isPinNodeLeased(node)) ||
            (!root && congestionNodeMask(docking.driverState(tile), type).testBit(node)) ||
            !visited.emplace(&tile, type, node).second)
            return;
        pending.push_back({&tile, type, node});
    };
    // Collect one unseen free node or remember a DST that can join the trace.
    // Called for the mapped output nodes and for their physical and Crossbar successors.

    visitSearchNodes(*driver.tile->cb_type, CB_NODE_LOCAL, driver.output_locals, [&](int local)
    {
        queue(*driver.tile, CB_NODE_LOCAL, local, true);
        return false;
    });
    while (!pending.empty())
    {
        if (visited.size() > allowance || docking.searchStopped() ||
            RouteSearchBudget::expired(&budget) || !InputRepairBudget::expand())
            return {};

        const auto [tile, type, node] = pending.back();
        pending.pop_back();
        countRouteSearchExpansion(RouteSearchEngine::forward_join);
        if (type == CB_NODE_SRC)
        {
            Device::JumpTargetCursor cursor;
            TileJumpTarget target;
            while (device.nextJumpTarget(*tile, node, cursor, target))
                if (target.tile)
                    queue(*target.tile, CB_NODE_DST, target.dst_node);
        }
        CrossbarTraversal::visitSuccessors(*tile->cb_type, type, node,
            [&](CBNodeNameType next_type, int next_node)
            {
                queue(*tile, next_type, next_node);
                return false;
            });
        if (type == CB_NODE_LOCAL)
            device.visitLocalTargets(*tile, node, [&](const TileLocalTarget &target)
            {
                if (target.tile)
                    queue(*target.tile, target.node_type, target.node);
                return false;
            });
    }
    proof.complete = !RouteSearchBudget::expired(&budget);
    return proof;
}
// Collect all possible RouteEndpoints anchors reachable from one fixed driver.
// Called by TraceRouteBackward::run().

// Identify persistent reverse marks in focused routing failure reproductions.
// Called by TraceRouteBackward::markDeadend().
void logBackwardDeadend(const fpga::Tile &tile, int dst)
{
    if (std::getenv("SCALEPNR_DEBUG_BACKWARD_DEADEND"))
        std::fprintf(stderr, "BACKWARD_DEADEND tile=(%d,%d) dst=%d\n",
                     tile.coord.x, tile.coord.y, dst);
}

} // namespace

// Read the immutable direction views prepared for a reverse hop.
// Called by TraceRouteBackward::next().
const DirectionMasks *TraceRouteBackward::backwardDirections(
    const BackwardResolveIndex &index, const fpga::Tile &tile)
{
    const auto &trace =
        index.shared_cache ? index.shared_cache->trace : index.trace;
    const auto rows = trace.dst_directions.find(&tile);
    return rows == trace.dst_directions.end() ? nullptr : &rows->second;
}

// Borrow a direction-group view; this lookup neither copies nor enumerates it.
// Called by TraceRouteBackward::isDeadend(), TraceRouteBackward::next() and TraceRouteBackward::tryBlockedTakeoff().
BackwardIncomingCursor
TraceRouteBackward::incomingCursor(const BackwardResolveIndex &index,
                        BackwardResolveKey key)
{
    const auto &trace =
        index.shared_cache ? index.shared_cache->trace : index.trace;
    const auto found = trace.hops.find(key);
    return {found == trace.hops.end() ? nullptr : &found->second};
}

// Read direct inverse masks already prepared for this immutable CB type.
// Called by TraceRouteBackward::next().
const BackwardCrossbarMasks *
TraceRouteBackward::reverseMasks(const BackwardResolveIndex &index,
                      const fpga::CBType &type)
{
    const auto &trace =
        index.shared_cache ? index.shared_cache->trace : index.trace;
    const auto found = trace.crossbars.find(&type);
    return found == trace.crossbars.end() ? nullptr : &found->second;
}

// Reverse jumps may terminate in the source Tile without another DST.
// Used in fanout_gap_replay.cpp.
// Dead-end status depends on the independently resolved predecessor links.
bool TraceRouteBackward::isDeadend(fpga::Tile &tile, int dst,
                                   fpga::Coord destination,
                                   BackwardResolveIndex &index)
{
    if (dst < 0 || !tile.cb.dst_deadend.nodes.testBit(dst))
        return false;
    RouteEndpoints::prepareBackwardTrace(index);
    auto incoming =
        incomingCursor(index, {tile.coord.x, tile.coord.y, dst});
    const auto *resource =
        fpga::Device::current().getTile(destination.x, destination.y);
    while (const auto *source = fastSearch(incoming, {0, 0}))
        if (source->tile->coord == destination ||
            (resource && resource->cb_coord == source->tile->coord))
            return false;
    return true;
}

// Propagate only persistent reverse DST marks; occupancy may later change.
// Called by TraceRouteBackward::next(), with calls in fanout_gap_replay.cpp.
// Every physical predecessor has its own Crossbar and persistent DST mask.
bool TraceRouteBackward::markDeadend(fpga::Tile &tile, int dst,
                                     const BackwardResolveIndex &index)
{
    if (dst < 0 || tile.cb.dst_deadend.nodes.testBit(dst))
        return false;

    const auto &incoming = index.shared_cache ? index.shared_cache->incoming
                                              : index.sources;
    const auto sources = incoming.find({tile.coord.x, tile.coord.y, dst});
    if (sources == incoming.end())
        return false;

    bool reached = false;
    for (const auto &source : sources->second)
    {
        if (!source.tile || !source.tile->cb_type)
            continue;
        reached = true;
        source.tile->cb_type->ensureDerivedMasks();
        const NodeMask eligible = source.tile->cb_type->valid_dst_nodes |
                                  source.tile->incoming_dst_nodes;
        // Reverse occupancy can also unwind or change after preemption.
        if ((eligible & ~source.tile->cb.dst_deadend.nodes) != NodeMask{})
            return false;
    }

    if (!reached)
        return false;
    tile.cb.dst_deadend.nodes.setBit(dst);
    logBackwardDeadend(tile, dst);
    return true;
}

// Log the backward trace Tile, DST and target coordinates.
// Called by TraceRouteBackward::next().
void TraceRouteBackward::debug_trace(std::ostream *out, fpga::Tile &tile,
                                     int dst, fpga::Coord source_hint)
{
    if (out)
        *out << "BACKWARD_TRACE tile=(" << tile.coord.x << ',' << tile.coord.y
             << ") dst=" << dst << " aim=(" << source_hint.x << ','
             << source_hint.y << ")\n";
}

// Log the result of probing a candidate Takeoff SRC.
// Called by TraceRouteBackward::next().
void TraceRouteBackward::debug_probe(std::ostream *out, fpga::Tile &tile,
                                     int src, bool accepted)
{
    if (out)
        *out << "BACKWARD_TRACE_PROBE tile=(" << tile.coord.x << ','
             << tile.coord.y << ") src=" << src << " accepted=" << accepted
             << '\n';
}

// Report the exact DST where the branch reached the current depth limit.
// Called by TraceRouteBackward::next().
void TraceRouteBackward::debug_depth_limit(std::ostream *out, fpga::Tile &tile,
                                           int dst, size_t depth)
{
    if (out)
        *out << "BACKWARD_TRACE_DEPTH_LIMIT tile=(" << tile.coord.x << ','
             << tile.coord.y << ") dst=" << dst << " depth=" << depth << '\n';
}

// Preserve the deepest failed route suffix without affecting search.
// Called by TraceRouteBackward::next().
void TraceRouteBackward::retain_failure(
    BackwardTakeoffRoute &result, fpga::Tile &tile, int dst,
    const std::vector<fpga::Wire> &reverse_edges,
    const TerminalIngress &ingress)
{
    if (reverse_edges.size() + ingress.suffix.size() >=
        result.diagnostic_fragments.size())
    {
        writeSuffix(result.diagnostic_fragments, reverse_edges, ingress);
        result.failure_tile = &tile;
        result.failure_dst = dst;
    }

}

// Prepend the exact typed Takeoff arcs and physical first jump to a traced suffix.
// Called by TraceRouteBackward::next() and TraceRouteBackward::tryBlockedTakeoff().
void TraceRouteBackward::prependTakeoff(std::vector<fpga::Wire> &path, const EdgeBuilder &edge,
                                      const BackwardTakeoffChoice &takeoff)
{
    auto jump = edge(takeoff.local, takeoff.joint, takeoff.joint2, true);
    if (!takeoff.local_edges.empty())
    {
        jump.type = fpga::Wire::WIRE_ROUTE_EDGE;
        jump.pos = ROUTE_POS_TRANSIT;
        jump.from_node_type = fpga::CB_NODE_SRC;
        jump.from_node = edge.source.src;
        jump.to_node_type = fpga::CB_NODE_DST;
        jump.to_node = edge.arrival_dst;
    }

    path.insert(path.begin(), std::move(jump));
    if (!takeoff.local_edges.empty())
    {
        path.insert(path.begin(), takeoff.local_edges.begin(), takeoff.local_edges.end());
        path.front().local = takeoff.local;
        path.front().pos = 0;
    }

    markGraphArrivals(path);
}

// Complete the known suffix at a packable driver with an exact first jump.
// Called by TraceRouteBackward::next().
// Each occupied Takeoff candidate needs an independent physical proof and cancellation check.
bool TraceRouteBackward::tryBlockedTakeoff(
    fpga::Tile &arrival_tile, int arrival_dst, fpga::Coord source_hint,
    BackwardResolveIndex &index, BackwardTakeoffRoute &result,
    const TerminalIngress &ingress, const BackwardResolveSource *known_source)
{
    if (!docking->blocked_driver_probe)
        return false;
    auto incoming = incomingCursor(
        index, {arrival_tile.coord.x, arrival_tile.coord.y, arrival_dst});
    auto source = known_source ? known_source : fastSearch(incoming, source_hint - arrival_tile.coord);
    for (; source && !docking->searchStopped();
         source = known_source ? nullptr : fastSearch(incoming, source_hint - arrival_tile.coord))
    {
        auto &tile = *source->tile;
        if (&tile != &arrival_tile && !RouteTileVisit::available(&tile))
            continue;
        BackwardTakeoffChoice takeoff;
        if (!docking->canPlaceIn(tile) ||
            !docking->blocked_driver_probe(tile, source->src, arrival_tile,
                                          arrival_dst, takeoff))
            continue;
        writeSuffix(result.fragments, reverse_edges, ingress);
        prependTakeoff(result.fragments, {arrival_tile, arrival_dst, *source}, takeoff);
        result.source_tile = &tile;
        result.source_src = source->src;
        result.takeoff = takeoff;
        result.takeoff_needs_preemption = true;
        result.success = true;
        return true;
    }

    return false;
}

// Recognize DSTs that can be the last backward hop before fixed-driver RouteEndpoints.
// Called by TraceRouteBackward::next().
// A fixed resource can expose its output on more than one routing Tile.
bool TraceRouteBackward::nearFixedDriver(const fpga::Tile &anchor) const
{
    for (const auto &driver : fixed_driver_tiles)
        if (driver.tile &&
            withinSearchWindow(anchor.coord, driver.tile->coord, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE))
            return true;
    return false;
}

bool TraceRouteBackward::tryForwardJoin(fpga::Tile &anchor, int dst,
                                               BackwardTakeoffRoute &result,
                                               const TerminalIngress &ingress,
                                               std::span<const FixedTakeoffReachability> reachability)
{
    for (size_t i = 0; i < fixed_driver_tiles.size(); ++i)
    {
        const auto &driver = fixed_driver_tiles[i];
        if (!driver.tile ||
            !withinSearchWindow(anchor.coord, driver.tile->coord, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE))
            continue;
        const auto dock = [&](const FixedTakeoffPreemptionProbe &preempt)
        {
            const size_t allowance =
                route_detail::full_search_states_per_hop * searchHopLimit(fpga::ROUTE_DIAGNOSTIC_RADIUS);
            size_t docking_left = allowance;
            const bool joined = fastSearchToTakeoffAnchor(
                *driver.tile, driver.output_locals, anchor, dst, result.fragments,
                docking_left, docking->search_cancel, preempt);
            result.expansions_used += allowance - docking_left;
            return joined;
        };
        // Projected Grounding may open a route from a free driver Takeoff.
        const auto &proof = reachability[i];
        const bool may_reach = !proof.complete || proof.landings.contains({&anchor, dst});
        if (!may_reach && RouteCongestionTrace::current)
            RouteCongestionTrace::current->stream()
                << "FIXED_TAKEOFF_DISCONNECTED driver=(" << driver.tile->coord.x << ','
                << driver.tile->coord.y << ") anchor=(" << anchor.coord.x << ','
                << anchor.coord.y << ")/" << dst << '\n';
        const bool free_takeoff = may_reach && dock({});
        const auto &preempt = docking->fixed_takeoff_preemption;
        if (!free_takeoff && (!preempt || !dock(preempt)))
            continue;

        result.source_tile = driver.tile;
        result.takeoff.local = result.fragments.front().local;
        if (!free_takeoff)
        {
            const auto &takeoff = result.fragments.front();
            result.source_src = takeoff.jump;
            result.takeoff.joint = takeoff.joint;
            result.takeoff.joint2 = takeoff.joint2;
            result.takeoff_needs_preemption = true;
        }

        else
        {
            for (const auto &edge : result.fragments)
            {
                if (edge.from == driver.tile->coord && edge.from_node_type == fpga::CB_NODE_SRC &&
                    edge.to_node_type == fpga::CB_NODE_DST)
                {
                    result.source_src = edge.from_node;
                    break;
                }

            }

        }

        result.fragments.insert(result.fragments.end(), reverse_edges.rbegin(), reverse_edges.rend());
        result.fragments.insert(result.fragments.end(), ingress.suffix.begin(), ingress.suffix.end());
        markGraphArrivals(result.fragments);
        result.used_fixed_takeoff = true;
        result.success = true;
        return true;
    }

    return false;
}
// Join the suffix through free RouteEndpoints or an independently proved occupied Takeoff.
// Called by TraceRouteBackward::next().
// A fixed endpoint can expose different output LOCALs on several routing Tiles.

bool TraceRouteBackward::next(fpga::Tile &arrival_tile, int arrival_dst,
                              fpga::Coord source_hint,
                              BackwardResolveIndex &index,
                              std::ostream *decisions,
                              BackwardTakeoffRoute &result, bool &stopped,
                              const TerminalIngress &ingress, size_t depth,
                              bool entering_tile, RouteSearchBudget *root_budget, size_t &remaining_expansions,
                              size_t depth_limit, bool &cutoff,
                              std::span<const FixedTakeoffReachability> reachability)
{
    const RouteTileVisit visit{entering_tile ? &arrival_tile : nullptr};
    if (!visit.accepted)
    {
        ++result.tile_visit_reject_count;
        return false;
    }

    stopped = docking->searchStopped() || remaining_expansions == 0;
    if (stopped || !RouteSearchBudget::enterSearch(root_budget))
    {
        result.expansion_limit_reached = remaining_expansions == 0;
        retain_failure(result, arrival_tile, arrival_dst, reverse_edges,
                       ingress);
        return true;
    }

    --remaining_expansions;
    result.free_terminal_ingress = true;
    ++result.expanded;
    countRouteSearchExpansion(engine);
    debug_trace(decisions, arrival_tile, arrival_dst, source_hint);
    if (!fixed_driver_tiles.empty())
    {
        if (tryForwardJoin(arrival_tile, arrival_dst, result, ingress, reachability))
            return true;
        if (docking->searchStopped())
        {
            stopped = true;
            retain_failure(result, arrival_tile, arrival_dst, reverse_edges, ingress);
            return true;
        }
    }

    if (depth >= depth_limit)
    {
        cutoff = true;
        debug_depth_limit(decisions, arrival_tile, arrival_dst, depth);
        retain_failure(result, arrival_tile, arrival_dst, reverse_edges, ingress);
        return false;
    }

    const auto search_stopped = [&]
    {
        return stopped || RouteSearchBudget::expired(root_budget);
    };
    const auto follow = [&](CrossbarTransit transit, size_t limit, bool &pass_cutoff)
    {
        auto incoming = incomingCursor(
            index, {arrival_tile.coord.x, arrival_tile.coord.y, arrival_dst});
        while (!search_stopped())
        {
            const auto *source = fastSearch(incoming, source_hint - arrival_tile.coord);
            if (!source)
                return false;

            if (transit == CrossbarTransit::direct)
                ++result.incoming_edges;
            auto &tile = *source->tile;
            if (jumpOvershootsTarget(arrival_tile.coord, tile.coord, source_hint))
                continue;
            if (&tile != &arrival_tile && !RouteTileVisit::available(&tile))
            {
                ++result.tile_visit_reject_count;
                continue;
            }

            const bool placement_allowed = docking->canPlaceIn(tile);
            if (tile.cb.src_busy.nodes.testBit(source->src))
            {
                if (placement_allowed && transit == CrossbarTransit::direct)
                {
                    if (tryBlockedTakeoff(arrival_tile, arrival_dst, source_hint,
                                          index, result, ingress, source))
                        return true;
                    docking->recordBackwardSourceBlock(result, tile,
                                                       source->src);
                }

                continue;
            }

            const bool marked =
                arrival_tile.cb.dst_deadend.nodes.testBit(arrival_dst);
            if (marked && !placement_allowed)
            {
                ++result.failure_cache_hits;
                continue;
            }

            BackwardTakeoffChoice takeoff;
            bool accepted = false;
            if (placement_allowed && transit == CrossbarTransit::direct)
            {
                ++result.probe_calls;
                accepted = docking->tryDriver(tile, source->src, takeoff);
                RouteSearchBudget::expired(root_budget);
                if (docking->searchStopped())
                {
                    stopped = true;
                    retain_failure(result, arrival_tile, arrival_dst, reverse_edges, ingress);
                    return true;
                }
                debug_probe(decisions, tile, source->src, accepted);
            }

            if (accepted && takeoff.local >= 0 &&
                canUsePhysicalJump(tile.cb, takeoff.local, source->src,
                                   takeoff.joint, takeoff.joint2, true))
            {
                writeSuffix(result.fragments, reverse_edges, ingress);
                prependTakeoff(result.fragments, {arrival_tile, arrival_dst, *source}, takeoff);
                result.source_tile = &tile;
                result.source_src = source->src;
                result.takeoff = takeoff;
                result.success = true;
                return true;
            }

            if (placement_allowed && transit == CrossbarTransit::direct &&
                tryBlockedTakeoff(arrival_tile, arrival_dst, source_hint,
                                  index, result, ingress, source))
                return true;

            if (marked)
                continue;

            const auto *masks = reverseMasks(index, *tile.cb_type);
            if (!masks)
                continue;
            NodeMask blocked_locals, blocked_joints;
            if (transit == CrossbarTransit::bridged)
            {
                blocked_joints = tile.cb.joint_busy.nodes | tile.cb.joint_dst_deadend.nodes |
                                 fpga::packedInputJointReservations(tile);
                blocked_locals = blockedTransitLocals(tile);
            }
            const bool joined = visitBackwardTransit(*tile.cb_type, *masks, backwardDirections(index, tile),
                source_hint - tile.coord, source->src, blocked_locals, blocked_joints,
                [&](int dst, const CrossbarPath *path)
            {
                const bool occupied_dst = tile.cb.dst_busy.nodes.testBit(dst);
                if (occupied_dst && !docking->blocked_driver_probe)
                {
                    docking->recordBackwardDstBlock(result, tile, dst, index);
                    return false;
                }
                if (tile.cb.dst_deadend.nodes.testBit(dst) &&
                    !docking->canPlaceAtReverseLanding(tile, dst, index) && !nearFixedDriver(tile))
                {
                    ++result.failure_cache_hits;
                    return false;
                }

                const size_t path_size = reverse_edges.size();
                HopLeases leases;
                leases.lease(tile.cb.src_busy.nodes, source->src);
                leases.lease(tile.cb.dst_busy.nodes, dst);
                const bool single_joint = path && !path->previous && path->bridge.type == fpga::CB_NODE_JOINT;
                const bool double_joint = path && path->previous && !path->previous->previous &&
                    path->bridge.type == fpga::CB_NODE_JOINT && path->previous->bridge.type == fpga::CB_NODE_JOINT;
                if (!path || single_joint || double_joint)
                {
                    const int joint = double_joint ? path->previous->bridge.node
                                                   : single_joint ? path->bridge.node : -1;
                    const int joint2 = double_joint ? path->bridge.node : -1;
                    reverse_edges.push_back(EdgeBuilder{arrival_tile, arrival_dst, *source}(dst, joint, joint2));
                }
                else
                {
                    arc(reverse_edges, tile.coord, fpga::CB_NODE_SRC, source->src,
                        arrival_tile.coord, fpga::CB_NODE_DST, arrival_dst);
                    reverse_edges.back().route_jump = source->route_jump;
                    const auto write_arcs = [&](const auto &self, const CrossbarPath *step) -> void
                    {
                        if (!step)
                            return;
                        self(self, step->previous);
                        const auto destination = reverse_edges.back().from_node_type;
                        const auto id = reverse_edges.back().from_node;
                        arc(reverse_edges, tile.coord, step->bridge.type, step->bridge.node,
                            tile.coord, static_cast<fpga::CBNodeNameType>(destination), id);
                    };
                    // The preceding fragment identifies the next node toward the sink.
                    // Called for typed reverse transit and recursively for each bridge.
                    write_arcs(write_arcs, path);
                    arc(reverse_edges, tile.coord, fpga::CB_NODE_DST, dst, tile.coord,
                        path->bridge.type, path->bridge.node);
                }

                if (withTransitLeases(tile, path, [&]
                {
                    return occupied_dst
                        ? tryBlockedTakeoff(tile, dst, source_hint, index, result, ingress)
                        : next(tile, dst, source_hint, index, decisions, result, stopped,
                               ingress, depth + 1, &tile != &arrival_tile, root_budget,
                               remaining_expansions, limit, pass_cutoff, reachability);
                }))
                    return true;
                reverse_edges.resize(path_size);
                return false;
            }, search_stopped, transit);
            if (joined)
                return true;
            if (transit == CrossbarTransit::direct)
                continue;
            const auto unchecked_joints = masks->source_joints.get(source->src).nodes & ~blocked_joints;
            forEachSearchNode(*tile.cb_type, fpga::CB_NODE_JOINT, unchecked_joints, [&](int joint)
            {
                if (search_stopped())
                    return true;
                if (masks->joint_dsts.get(joint).nodes == NodeMask{})
                    markJointDstDeadend(tile, joint, &index, root_budget);
                return false;
            });
        }

        return false;
    };
    // Follow all compatible incoming JUMPs for this phase and its branch limit.
    // Called by the direct pass and each bridged pass in next().

    if (follow(CrossbarTransit::direct, depth_limit, cutoff))
        return true;

    const size_t remaining_hops = depth_limit - depth;
    if (iterativeFastSearch(arrival_tile.coord, source_hint, remaining_hops,
        [&](size_t limit, bool &pass_cutoff)
        {
            const bool joined = follow(CrossbarTransit::bridged, depth + limit, pass_cutoff);
            cutoff |= pass_cutoff && limit == remaining_hops;
            return joined;
        }, search_stopped))
        return true;

    if (!search_stopped() && markDeadend(arrival_tile, arrival_dst, index))
        ++result.failed_states;
    retain_failure(result, arrival_tile, arrival_dst, reverse_edges, ingress);
    return false;
}
// Trace incoming JUMPs toward the driver within the overshoot, visit, and depth limits.
// Called by TraceRouteBackward::IngressVisitor::operator() and TraceRouteBackward::next().

bool TraceRouteBackward::IngressVisitor::operator()(
    const BackwardTerminalIngress &ingress) const
{
    trace.reverse_edges.clear();
    size_t remaining_expansions = trace.max_expansions;
    result.expansion_limit_reached = false;
    RouteSearchBudget budget{"fastSearchBackward"};
    bool cutoff = false;
    const size_t depth_limit = 10 * fastSearchStep(ingress.tile->coord, source_hint);
    const bool joined = trace.next(*ingress.tile, ingress.dst, source_hint, index, decisions,
                                   result, stopped, ingress, 0,
                                   RouteTileVisit::visits(*ingress.tile) == 0, &budget,
                                   remaining_expansions, depth_limit, cutoff, reachability);
    result.expansions_used += trace.max_expansions - remaining_expansions;
    if (!RouteSearchBudget::expired(&budget) && !result.expansion_limit_reached)
        return joined;
    result.success = false;
    result.source_tile = nullptr;
    result.source_src = -1;
    result.takeoff = {};
    result.used_fixed_takeoff = false;
    result.takeoff_needs_preemption = false;
    result.fragments.clear();
    result.expansion_limit_reached = remaining_expansions == 0;
    stopped = trace.docking->searchStopped();
    return stopped;
}
// Give the ingress one allowance for direct tracing and all bridged passes.
// Passed by TraceRouteBackward::run() to RouteEndpoints::visitLeasedIngress() and RouteEndpoints::visitBackwardTerminals().

// Establish one attempt context with the sink's packing reservations.
// Called by traceBackwardToTakeoff().
BackwardTakeoffRoute TraceRouteBackward::run(fpga::Tile &target, NodeMask pins,
                                             fpga::Coord source_hint,
                                             BackwardResolveIndex &index,
                                             std::ostream *decisions,
                                             const BackwardTerminalIngress *grounding,
                                             const NodeMask &reserved_terminal_joints)
{
    BackwardTakeoffRoute result;
    bool stopped = false;
    result.failure_tile = &target;
    if (!target.cb_type || !docking ||
        (!docking->hasDriver() && !docking->blocked_driver_probe && fixed_driver_tiles.empty()))
        return result;
    RouteEndpoints::prepareBackwardTrace(index);
    size_t grounding_expansions = max_expansions;
    std::vector<FixedTakeoffReachability> reachability;
    reachability.reserve(fixed_driver_tiles.size());
    for (const auto &driver : fixed_driver_tiles)
        reachability.push_back(fixedTakeoffReachability(driver, *docking));
    const IngressVisitor visit{*this, source_hint, index, decisions, result, stopped, reachability};
    if (grounding)
        docking->visitLeasedIngress(*grounding, target, visit);
    else
        docking->visitBackwardTerminals(target, pins, source_hint, index, decisions,
                                       result, stopped, grounding_expansions,
                                       reserved_terminal_joints, visit);
    result.expansions_used += max_expansions - grounding_expansions;
    return result;
}
// Start a backward attempt with independent Grounding and transit allowances.
// Called by traceBackwardToTakeoff().
// Each driver's mapped routing Tile has its own five-Tile lease and connectivity checks.

// Trace back from a sink while preserving the JOINTs reserved for other packed inputs.
// Called by RouteDesign::driverMoving(), with calls in 1.1_start_from_local_also_preemption.cpp,
// 1.2_trace_backward.cpp, 1.4_trace_docking_5x5.cpp, 4.1_fixed_driver_takeoff.cpp, backwards_resolve.cpp,
// fanout_gap_replay.cpp, source_boundary_restarts.cpp and source_local_output.cpp.
BackwardTakeoffRoute traceBackwardToTakeoff(
    fpga::Tile &target, NodeMask pins, fpga::Coord source_hint,
    BackwardResolveIndex &index, const BackwardTakeoffProbe &probe,
    const BackwardTakeoffCancel &cancel,
    const BackwardTakeoffStateView *state_view, std::ostream *decisions,
    size_t max_expansions, const RouteEndpoints::PlacementAllowed &placement_allowed,
    RouteSearchEngine engine, BackwardBlockedTakeoffProbe blocked_driver_probe,
    std::span<const FixedDriverTakeoff> fixed_driver_tiles,
    FixedTakeoffPreemptionProbe fixed_takeoff_preemption,
    const BackwardTerminalIngress *grounding,
    const NodeMask &reserved_terminal_joints)
{
    RouteEndpoints docking;
    docking.placement_allowed = placement_allowed;
    docking.driver_probe = &probe;
    docking.blocked_driver_probe = std::move(blocked_driver_probe);
    docking.fixed_takeoff_preemption = std::move(fixed_takeoff_preemption);
    docking.search_cancel = &cancel;
    docking.driver_state = state_view;
    TraceRouteBackward trace;
    trace.docking = &docking;
    trace.fixed_driver_tiles = fixed_driver_tiles;
    trace.engine = engine;
    trace.max_expansions = max_expansions;
    return trace.run(target, pins, source_hint, index, decisions, grounding,
                     reserved_terminal_joints);
}

} // namespace pnr
