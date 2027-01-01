#include "ForwardPruning.h"
#include "FastSearch.h"
#include "FastSearchTree.h"
#include "RouteLanding.h"
#include "ForwardRouteProjection.h"
#include "JumpDistance.h"
#include "InputRepairBudget.h"
#include "MovingRollback.h"
#include "RouteMoving.h"
#include "TraceRouteForward.h"
#include "RouteDiagnostic.h"
#include "RouteHelpers.h"
#include "Device.h"
#include "RouteEndpoints.h"
#include "RouteSearchBudget.h"
#include "RouteSearchStack.h"
#include "RouteTaskTiming.h"
#include "RouteTileVisit.h"
#include "TraceRouteCommon.h"

#include <algorithm>
#include <array>
#include <cassert>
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
namespace
{
using route_detail::ROUTE_POS_SOURCE;
using route_detail::ROUTE_POS_TRANSIT;
using route_detail::ROUTE_POS_FORK;

// Check whether a marked JUMP can Ground at a mapped or placeable endpoint.
// Called by TraceRouteForward::canFinishJump() and TraceRouteForward::visitAllFastForward().
bool canGroundMarkedAnchor(const RouteEndpoints &docking, fpga::Tile &tile,
                            fpga::Coord aim, RouteSearchBudget *placement_budget)
{
    if (!docking.terminal_tiles.empty())
        return std::ranges::find(docking.terminal_tiles, &tile) !=
               docking.terminal_tiles.end();
    if (docking.sink)
        return docking.canPlaceIn(tile, placement_budget);
    return isDestinationRouteTile(tile, aim);
}

} // namespace

// Preserve marked departures that reach the requested Tile directly.
// Called by Moving output checks, clock routing and fanout_gap_replay.cpp.
bool TraceRouteForward::isDeadend(fpga::Tile &tile, int src,
                                  fpga::Coord destination)
{
    if (src < 0 || !tile.cb.src_deadend.nodes.testBit(src))
        return false;
    return !visitAllForwardJumpTargets(fpga::Device::current(), tile, src, [&](const fpga::TileJumpTarget &target)
    {
        return target.tile && isDestinationRouteTile(*target.tile, destination);
    }, [] { return false; });
}

// Keep a marked JUMP if any resolved anchor can finish the connection.
// Called by TraceRouteForward::visitAllFastForward().
// Each physical anchor can lead to a different Crossbar and packing result.
// Check all destinations before skipping a marked SRC.
// Called by TraceRouteForward::visitAllFastForward().
bool TraceRouteForward::canFinishJump(fpga::Tile &tile, int src,
                                      fpga::Coord aim, RouteSearchBudget *placement_budget) const
{
    return visitAllForwardJumpTargets(fpga::Device::current(), tile, src, [&](const fpga::TileJumpTarget &target)
    {
        return target.tile && canGroundMarkedAnchor(*docking, *target.tile, aim, placement_budget);
    }, [] { return false; });
}

// Learn a transit mark on the departure SRC, not on the arrival node.
// Called by TraceRouteForward::recordDeadend(), with calls in fanout_gap_replay.cpp.
//
// One SRC can lead to several physical anchors. A single unmarked exit at
// any target prevents propagation, so inspect the complete valid SRC mask
// at every target. An empty mask has no such exit, but seeing no target
// at all is not evidence of exhaustion. A missing Tile or Crossbar type
// also leaves the forward proof incomplete.
//
// A dedicated LOCAL-to-LOCAL link may bypass the SRC mask. This safeguard
// is deliberately Tile-wide: it does not test whether this particular
// arrival can reach the link. Do not narrow it without accounting for
// those continuations separately.
//
// Lease rollback preserves learned marks. A currently occupied exit may
// become available after rollback or preemption, so filtering the mask by
// occupancy would turn a temporary conflict into a persistent rejection.
// A failed placement probe is not evidence of transit exhaustion either.
// Conversely, a transit mark does not rule out finishing at an anchor;
// canFinishJump() checks that question separately.
// Propagate a dead end only when every resolved exit is exhausted.
// Called by recordDeadend() and the forward trace regressions.
bool TraceRouteForward::markDeadend(fpga::Tile &tile, int src)
{
    if (src < 0 || tile.cb.src_deadend.nodes.testBit(src))
        return false;
    bool reached = false;
    const bool live = visitAllForwardJumpTargets(fpga::Device::current(), tile, src, [&](const fpga::TileJumpTarget &target)
    {
        reached = true;
        if (!target.tile || !target.tile->cb_type)
            return true;
        target.tile->cb_type->ensureDerivedMasks();
        if (!target.tile->cb_type->local_by_local.values.empty())
            return true; // A dedicated LOCAL link can leave without a SRC.
        const NodeMask eligible = target.tile->cb_type->valid_src_nodes;
        // Only persistent marks can prove a persistent failure. Occupancy,
        // including this prefix's leases, may be released or preempted.
        return (eligible & ~target.tile->cb.src_deadend.nodes) != NodeMask{};
    }, [] { return false; });

    if (!reached || live)
        return false;
    tile.cb.src_deadend.nodes.setBit(src);
    return true;
}

// Failure replay can read the marks that were visible to the original walk.
// Called by TraceRouteForward::visitAllFastForward().
bool TraceRouteForward::markedForTransit(fpga::Tile &tile, int src) const
{
    if (!tile.cb.src_deadend.nodes.testBit(src))
        return false;
    const auto *replay = diagnostic ? diagnostic->deadend_replay : nullptr;
    return !replay || !replay->replaying ||
           !replay->learned.contains({&tile, fpga::CB_NODE_SRC, src});
}

// Report a newly learned mark without deriving it from failed placement probes.
// Called by TraceRouteForward::visitAllFastForward().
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
// Called by TraceRouteForward::visitAllFastForward().
void TraceRouteForward::rememberExhaustion(fpga::Coord coord,
                                           fpga::CBNodeNameType type,
                                           int node, size_t depth)
{
    if (!budget_exhausted && depth > exhausted_hop.depth)
        exhausted_hop = {coord, type, node, depth};
}

// Try a fixed Takeoff or follow each angle-ordered SRC through its exact local path.
// Called by takeoff_detail::selectSources() and takeoff_detail::visitFirstJumps().
// The compact connectivity list contains individual SRC IDs at unrelated mask positions.
static bool visitTakeoffSources(const TakeoffSources &request, RouteSearchBudget &budget)
{
    const auto &[from, angle, excluded_srcs, required_src, cancel, visit, reserved_joints] = request;
    const auto &[owner, kind, node] = from;
    auto &tile = *owner;
    // Stop selecting SRCs once the current Takeoff has exhausted its budget.
    // Called by visitTakeoffSources() and visitAllSourcesByAngle().
    const auto stopped = [&] { return cancel() || !budget.states_left || RouteSearchBudget::expired(&budget); };
    if (!tile.cb_type || node < 0 || node >= CB_MAX_NODES || stopped())
        return false;
    tile.cb_type->ensureDerivedMasks();
    const auto *connected = CrossbarTraversal::srcNodes(*tile.cb_type, kind, node);
    if (!connected)
        return false;
    NodeMask rejected = reserved_joints ? *reserved_joints : NodeMask{};
    // Exclude occupied JOINTs only after a rejected replacement proof.
    // Called for the requested SRC or by the angle-ordered loop below.
    const auto try_src = [&](int src)
    {
        if (!budget.consumeState())
            return false;
        const auto path = selectTakeoffPath(tile, kind, node, src, rejected, true);
        if (!path)
            return false;
        const auto &busy = tile.cb.joint_busy.nodes;
        const bool occupied = path->joint >= 0 && busy.testBit(path->joint);
        const bool occupied2 = path->joint2 >= 0 && busy.testBit(path->joint2);
        const auto decision = visit(src, *path);
        if (decision == TakeoffDecision::reject)
        {
            if (occupied)
                rejected.setBit(path->joint);
            if (occupied2)
                rejected.setBit(path->joint2);
        }
        return decision == TakeoffDecision::accept;
    };
    if (required_src >= 0)
        return !excluded_srcs.testBit(required_src) && std::ranges::find(*connected, required_src) != connected->end()
            && try_src(required_src);
    NodeMask sources;
    for (int src : *connected)
        if (!excluded_srcs.testBit(src))
            sources.setBit(src);
    return visitAllSourcesByAngle(*tile.cb_type, angle, sources, try_src, stopped);
}

// Follow typed output paths using the caller's projected resource checks.
// Called by visitTakeoff() for TakeoffMappedPath.
bool takeoff_detail::visitMappedPaths(const TakeoffMappedPath &request)
{
    return visitAllMappedPinPaths(request.tile, request.local, LocalSearchDirection::output,
                           request.available, request.visit, request.depth);
}

// Inspect direct free SRCs from one mapped LOCAL under a shared target scan budget.
// Called by visitTakeoff() for TakeoffDirectArrivals.
bool takeoff_detail::visitDirectArrivals(const TakeoffDirectArrivals &request)
{
    const auto &tile = request.tile;
    const auto sources = tile.cb_type->local_src.get(request.local).nodes & ~tile.cb.src_busy.nodes;
    return TraceRouteForward{}.visitAllFastForward(TraceRouteForward::DirectJumps{
        tile, request.angle, sources, request.visit, request.stopped});
}

// Offer compact output paths without resolving their physical destinations.
// Called by visitTakeoff() for TakeoffSources.
bool takeoff_detail::selectSources(const TakeoffSources &request)
{
    RouteSearchBudget budget{"fastForwardSearch"};
    return RouteSearchBudget::enterSearch(&budget) && visitTakeoffSources(request, budget);
}

// Resolve each Takeoff in angle order until the caller accepts a route or cancels.
// Called by visitTakeoff() for TakeoffJump.
// One SRC can have several Tile targets with different reachability and occupancy.
bool takeoff_detail::visitFirstJumps(const TakeoffJump &request)
{
    using namespace fpga;
    const auto &[from, aim, stopped, visit, reserved_joints, overshoot_tiles] = request;
    const auto &[owner, kind, node] = from;
    auto &tile = *owner;
    RouteSearchBudget budget{"fastForwardSearch"};
    if (!RouteSearchBudget::enterSearch(&budget))
        return false;
    // Cancel the SRC and target scans together when their caller stops.
    // Called by visitTakeoffSources() and visitAllForwardJumpTargets().
    const auto cancelled = [&] { return stopped() || !budget.states_left || RouteSearchBudget::expired(&budget); };
    const Coord angle = aim.x >= 0 && aim.y >= 0 ? aim - tile.coord : Coord{0, 0};
    return visitTakeoffSources({from, angle, {}, -1, cancelled, [&](int src, LocalPath path)
    {
        auto decision = TakeoffDecision::skip;
        // Materialize the exact Takeoff selected by selectTakeoffPath().
        // Called by visitAllForwardJumpTargets() while its departure remains active.
        visitAllForwardJumpTargets(Device::current(), tile, src, [&](const TileJumpTarget &target)
        {
            if (!budget.consumeState() || !target.tile || !target.tile->cb_type || target.dst_node < 0 ||
                jumpOvershootsTarget(tile.coord, target.tile->coord, aim, overshoot_tiles) ||
                (kind == fpga::CB_NODE_DST && target.tile == &tile && target.dst_node == node))
                return false;
            Wire takeoff;
            takeoff.from = tile.coord;
            takeoff.to = target.tile->coord;
            takeoff.local = node;
            takeoff.jump = src;
            takeoff.route_jump = target.jump_node;
            takeoff.dst = target.dst_node;
            takeoff.joint = path.joint;
            takeoff.joint2 = path.joint2;
            takeoff.pos = kind == fpga::CB_NODE_DST ? route_detail::ROUTE_POS_FORK : route_detail::ROUTE_POS_SOURCE;
            takeoff.owns_dst = kind != fpga::CB_NODE_DST;
            if (const auto *name = tile.cb_type->nodeName(kind, node))
                takeoff.from_wire_name = *name;
            takeoff.src_wire_name = srcWireName(tile, kind, node, src, path.joint,
                                                std::string(takeoff.from_wire_name));
            takeoff.dst_wire_name = target.dst_wire;
            const RouteSearchBudget::Pause pause{&budget};
            decision = visit(takeoff, *target.tile);
            return decision != TakeoffDecision::skip;
        }, cancelled);
        return decision;
    }, &reserved_joints}, budget);
}

// Trace angle-ranked exits and keep typed departures from shared relays unowned.
// Called by visitForward(), visitAllFastPathsToAnchor(), takeoff_detail::visitDirectArrivals(),
// driverMoving(), visitAllClockTreePaths(), visitAllFastForward() and direct traversal tests.
bool TraceRouteForward::visitAllFastForward(const ForwardRequest &request)
{
    if (const auto *clock = std::get_if<std::reference_wrapper<const ClockLayer>>(&request))
    {
        const auto &[device, nodes, reached, admit] = clock->get();
        if (!routeSearchHasStackRoom())
            return false;
        std::vector<TreeSearchNode> next;
        for (const auto &current : nodes)
        {
            const auto action = reached(current);
            if (action == SearchStep::done)
                return true;
            if (action == SearchStep::expand)
                visitAllClockTreeEdges(device, current, [&](const TreeSearchNode &child)
                {
                    if (admit(current, child))
                        next.push_back(child);
                    return false;
                });
        }
        const ClockLayer layer{device, next, reached, admit};
        return !next.empty() && visitAllFastForward(std::cref(layer));
    }
    if (const auto *probe = std::get_if<DirectJumps>(&request))
    {
        RouteSearchBudget budget{"fastForwardSearch"};
        if (!RouteSearchBudget::enterSearch(&budget))
            return false;
        // Stop both the ordered SRC scan and its individual JUMP continuations.
        // Called by visitAllSourcesByAngle() and visitAllForwardJumpTargets().
        const auto stopped = [&]
        {
            return probe->stopped() || !budget.states_left || RouteSearchBudget::expired(&budget);
        };
        return visitAllSourcesByAngle(*probe->tile.cb_type, probe->angle, probe->sources, [&](int src)
        {
            return visitAllForwardJumpTargets(fpga::Device::current(), probe->tile, src, [&](const auto &target)
            {
                if (!budget.consumeState())
                    return false;
                const RouteSearchBudget::Pause pause{&budget};
                return probe->visit(src, target);
            }, stopped);
        }, stopped);
    }
    const auto &[pass, from, step] = std::get<ForwardRoute>(request);
    auto &tile = *from.tile;
    const auto type = from.type;
    const int arrival = from.node;
    auto *net_budget = &pass.budget;
    auto *trace_leases = step.leases;
    if (!routeSearchHasStackRoom() || (projection && projection->stopped()))
        return false;
    // Compute the current expansion offset from this root's remaining states.
    // Called by visitAllFastForward() for the current STEP and branch boundaries.
    const auto used = [&] { return max_expansions - net_budget->states_left; };
    if (!RouteSearchBudget::enterExpansion(net_budget, step.depth == 1, used()))
    {
        cancelled = true;
        return false;
    }
    const bool joins_suffix = join_tile == &tile && type == fpga::CB_NODE_DST && arrival == join_dst;
    auto &state = projection ? projection->state(tile) : tile.cb;
    const auto visits = projection ? state.route_visits : RouteTileVisit::visits(tile);
    auto *visited_tile = step.same_tile_depth == 1 && (!joins_suffix || visits == 0)
        ? &tile : nullptr;
    std::optional<RouteTileVisit> visit(std::in_place, visited_tile, &state);
    if (!visit->accepted)
    {
        ++tile_visit_rejects;
        return false;
    }
    const auto leave = [&] { visit.reset(); };
    // Release and restore this Tile visit while the reached sink owns the call stack.
    // Called by TracePathLeases when folding a Forward placement candidate.
    const auto reenter = [&]
    {
        visit.emplace(visited_tile, &state);
        return visit->accepted;
    };
    const TracePathLeases visited{trace_leases, leave, reenter};
    trace_leases = docking->commit_reached_sink ? &visited : nullptr;

    // Sample the stage periodically during fast transit.
    if ((step.depth == 1 || (used() & 255) == 0) && docking->searchStopped())
    {
        cancelled = true;
        return false;
    }
    if (used() >= step.expansion_end && step.expansion_end < max_expansions)
        return false;
    if (!net_budget->states_left ||
        (!projection && max_hops != std::numeric_limits<size_t>::max() &&
         !InputRepairBudget::expand()))
    {
        cancelled = true;
        budget_exhausted = !RouteSearchBudget::timedOut(net_budget);
        return false;
    }

    --net_budget->states_left;
    const size_t cursor = pass.states_entered++;
    const bool root = step.depth == 1;
    // A preempted Takeoff already supplied the first JUMP. Its busy DST
    // belongs to the victim until commit and must be leased by the new route.
    const bool fork = root && fragments.empty() && type == fpga::CB_NODE_DST &&
                      state.dst_busy.nodes.testBit(arrival);
    if (!root && !joins_suffix && RouteEndpoints::terminalMask(state, type).testBit(arrival))
        return false;
    if (!tile.cb_type)
        return false;
    tile.cb_type->ensureDerivedMasks();
    ++expanded;
    countRouteSearchExpansion(engine);
    if (joins_suffix)
    {
        if (accept_join && !(*accept_join)(fragments))
            return false;
        if (trace_leases)
        {
            // Complete a fixed Takeoff with the forward and backward temporary leases suspended.
            // Called at the exact join between the two traces.
            const auto finish_join = [&]
            {
                const RouteSearchBudget::Pause pause{net_budget};
                return !RouteSearchBudget::expired(net_budget) &&
                    docking->commit_reached_sink(fragments, anchor);
            };
            return success = trace_leases->withLiveLeases(finish_join);
        }
        return success = true;
    }
    RouteDiagnostic::PathScope diagnostic_scope{diagnostic, tile, type,
                                                       arrival, cursor};
    if (diagnostic)
    {
        diagnostic->attach_deadline_stream();
        diagnostic->enter(tile, type, arrival, pass.aim, cursor, step.parent, step.depth,
                          step.same_tile_depth, *this);
        diagnostic->state(cursor, step.parent, tile, type, arrival);
    }

    // RouteEndpoints owns terminal enumeration; this call owns only one Tile hop.
    const bool terminal_within_bounds = !step.placement_bounds || step.placement_bounds->contains(tile.coord);
    const size_t before_terminal = fragments.size();
    const bool owned_anchor = before_terminal && fragments.back().owns_anchor;
    // A mapped input cannot Ground directly on a transit Tile. Avoid
    // suspending the search timer for a callback that would return immediately.
    const bool mapped = docking->sink_probe_mode == RouteEndpoints::SinkProbeMode::mapped_landing;
    // Exact Takeoffs finish at joins_suffix above. They have no sink callback to time.
    const bool probe_terminal = !join_tile && terminal_within_bounds &&
        ((!mapped && !projection) || std::ranges::find(docking->terminal_tiles, &tile) != docking->terminal_tiles.end());
    bool lost_arrival = false;
    // Offer one packed terminal and undo its fragments on rejection.
    // Called by visitAllFastForward() for the first slot and any remaining slots at a dead end.
    const auto try_terminal = [&]()
    {
        if (projection)
            return success = projection->finish_local({&tile, type, arrival}, {pass.depth_limit - (step.depth - 1), &step.cutoff});
        if (diagnostic &&
            ((type == fpga::CB_NODE_DST && docking->canProbeSink(tile, net_budget)) ||
             (type == fpga::CB_NODE_LOCAL && docking->hasLocalTerminal() &&
              !tile.cb.local_busy.nodes.testBit(arrival))))
            diagnostic->before_probe(type, docking->hasLocalTerminal());
        if (!visitLanding({*docking, fragments},
                          LandingArrival{.tile = tile, .type = type, .node = arrival, .root_dst = fork, .terminal_only = step.terminal_only},
                          {.budget = net_budget, .depth = {pass.depth_limit - (step.depth - 1), &step.cutoff}}) ||
            RouteSearchBudget::expired(net_budget))
            return false;

        const bool arrival_was_leased = RouteEndpoints::terminalMask(state, type).testBit(arrival);
        // Publish the reached placement and complete its connections against live leases.
        // Called by the active lease scopes once a Forward terminal has been reached.
        const auto finish_sink = [&]
        {
            const RouteSearchBudget::Pause pause{net_budget};
            if (RouteSearchBudget::expired(net_budget))
                return false;
            if (diagnostic && diagnostic->decisions)
                *diagnostic->decisions << "FORWARD_FOLD_SINK state=" << cursor << " anchor=" << anchor << '\n';
            return docking->commit_reached_sink(fragments, anchor);
        };
        if (!trace_leases || trace_leases->withLiveLeases(finish_sink))
        {
            success = true;
            if (diagnostic)
                diagnostic->grounded(cursor, type == fpga::CB_NODE_LOCAL);
            return true;
        }

        fragments.resize(before_terminal);
        if (before_terminal)
            fragments.back().owns_anchor = owned_anchor;
        cancelled = docking->searchStopped();
        if (cancelled || !trace_leases->available ||
            RouteEndpoints::terminalMask(state, type).testBit(arrival) != arrival_was_leased)
        {
            lost_arrival = true;
            return false;
        }
        return false;
    };
    if (probe_terminal)
    {
        const bool moving_sink = trace_leases && docking->placement_allowed &&
            docking->terminal_tiles.empty() && type == fpga::CB_NODE_DST;
        const size_t trials = moving_sink ? MovingRollback::remainingPlacements(route_detail::moving_depth_limit) : 0;
        if (try_terminal())
            return true;
        if (cancelled || (trace_leases && !trace_leases->available) || lost_arrival)
            return false;
        // A DST wired only to LOCALs can serve other slots. Keep the ordinary
        // traversal order at SRC or JOINT exits even if their leases are busy.
        // Only a charged placement advances the tried set in sinkMoving().
        if (trials > 1 && MovingRollback::remainingPlacements(route_detail::moving_depth_limit) < trials &&
            tile.cb_type->dst_src.get(arrival).nodes == NodeMask{} &&
            tile.cb_type->dst_joint.get(arrival).nodes == NodeMask{} &&
            freeTransitSources(tile, arrival) == NodeMask{})
        {
            for (size_t left = trials - 1; left && !RouteSearchBudget::expired(net_budget); --left)
            {
                if (try_terminal())
                    return true;
                if (cancelled || !trace_leases->available || lost_arrival)
                    return false;
                if (MovingRollback::remainingPlacements(route_detail::moving_depth_limit) >= left)
                    break;
            }
        }
    }
    // enterExpansion() already checks transit. Recheck after a terminal callback.
    if (probe_terminal && RouteSearchBudget::expired(net_budget))
    {
        cancelled = true;
        return false;
    }

    // Check the endpoint window before trying fast exits.
    // Test each mapped sink independently before pausing for reverse Landing.
    // Called by visitAllFastForward() on transit Tiles during a placed Forward trace.
    const bool check_approach = !mapped || probe_terminal ||
        std::ranges::any_of(docking->terminal_tiles, [&](const auto *target)
        {
            return target && withinSearchWindow(tile.coord, target->coord, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
        });
    const auto approach = check_approach ? finishApproach(tile, type, arrival, step.terminal_only, cursor, net_budget)
                                         : RouteEndpoints::ApproachResult::continue_trace;
    if (approach == RouteEndpoints::ApproachResult::connected)
        return true;
    const bool only_mapped_anchor = approach == RouteEndpoints::ApproachResult::failed &&
        engine == RouteSearchEngine::moving_destination && type == fpga::CB_NODE_DST &&
        !docking->terminal_tiles.empty();
    if (approach != RouteEndpoints::ApproachResult::continue_trace && !only_mapped_anchor)
    {
        if (step.landing_depends_on_departure && approach == RouteEndpoints::ApproachResult::failed)
            *step.landing_depends_on_departure = true;
        rememberExhaustion(tile.coord, type, arrival, step.depth);
        budget_exhausted = approach == RouteEndpoints::ApproachResult::anchor_budget_exhausted;
        cancelled = budget_exhausted || approach == RouteEndpoints::ApproachResult::budget_exhausted;
        return false;
    }
    if (cancelled)
        return false;

    if (!docking->canContinueIn(tile))
    {
        rememberExhaustion(tile.coord, type, arrival, step.depth);
        return false;
    }
    if (type == fpga::CB_NODE_LOCAL &&
        docking->blocksReservedTransit(tile, arrival, root))
        return false;
    if (step.depth - 1 >= pass.depth_limit)
    {
        // This arrival has already tried its terminal. Deepening cannot help a
        // Tile with no outgoing JUMPs unless a local terminal still needs a turn.
        step.cutoff |= docking->hasLocalTerminal() || !tile.cb_type->dst_by_src.values.empty();
        rememberExhaustion(tile.coord, type, arrival, step.depth);
        if (partial_prefix && type == fpga::CB_NODE_DST &&
            !fragments.empty() && fragments.back().from != tile.coord)
        {
            const size_t distance = std::max(std::abs(pass.destination.x - tile.coord.x),
                                             std::abs(pass.destination.y - tile.coord.y));
            if (distance < partial_distance)
            {
                *partial_prefix = fragments;
                partial_anchor = tile.coord;
                partial_dst = arrival;
                partial_distance = distance;
            }

        }

        return false;
    }

    static const NodeMask empty_mask;
    const bool has_aim = pass.aim.x >= 0 && pass.aim.y >= 0;
    const bool fixed_target = !docking->terminal_tiles.empty();
    const bool check_overshoot = fixed_target &&
        !(root && type == fpga::CB_NODE_LOCAL && pass.depth_limit == 1 && docking->allow_long_takeoff);
    const fpga::Coord angle = has_aim ? pass.aim - tile.coord : fpga::Coord{0, 0};
    RouteSearchBudget::NodeProbeTimer probe_timer;
    const auto stopped = [&]
    {
        return cancelled || (trace_leases && !trace_leases->available) ||
               (step.expansion_end < max_expansions && used() >= step.expansion_end) ||
               (projection ? projection->stopped() : probe_timer.expired(net_budget));
    };
    // Open placement already checks the complete local path from the root through visitAllMappedPinPaths().
    // A terminal accepted outside that callback would skip installation and incident routing.
    const bool probe_local_terminal = !docking->commit_reached_sink && terminal_within_bounds && docking->hasLocalTerminal() &&
        (docking->terminal_tiles.empty() ||
         std::ranges::find(docking->terminal_tiles, &tile) != docking->terminal_tiles.end());
    if (diagnostic)
        diagnostic->busy_exits(cursor, tile, forwardSearchMasks(*tile.cb_type, type, arrival).sources, -1, *this);
    auto *placement_budget = docking->sink_probe_mode == RouteEndpoints::SinkProbeMode::simple ? nullptr : net_budget;
    const bool report_busy = blocked_jump && !root;
    const auto &excluded_sources = report_busy ? empty_mask : state.src_busy.nodes;
    // Use the same destination bounds and failed depths before and after resolving a relay.
    // Called by follow_target() and allow_bridge() when forward pruning is active.
    const auto allows_target = [&](const fpga::TileJumpTarget &target, const BackwardResolveKey &key,
                                   size_t available, bool &pass_cutoff)
    {
        if (projection && !projection->allows_arrival(*target.tile, target.dst_node, available,
                                                       pass_cutoff, pass.pruning->failed.size()))
            return false;
        if (target.tile == join_tile && target.dst_node == join_dst)
            return true;
        if (!available || (!projection && !pass.pruning->canFinish(*target.tile, target.dst_node, available - 1, root)))
        {
            pass_cutoff = true;
            return false;
        }
        const auto prior = pass.pruning->failed.find(key);
        if (prior == pass.pruning->failed.end() || prior->second < available - 1)
            return true;
        ++failure_cache_hits;
        pass_cutoff |= prior->second != std::numeric_limits<size_t>::max();
        return false;
    };
    // Try each resolved destination once within this depth pass.
    // Called by the SRC, ordered direct, and bridged phases of visitAllFastForward().
    const auto follow_jump = [&](int src, const CrossbarPath *path, size_t limit, bool &pass_cutoff,
                                 size_t branch_end, bool exact_join_only = false,
                                 bool *check_departure = nullptr)
    {
        const size_t jump_depth = step.depth + (path ? path->depth : 0);
        const bool marked = !projection && !pass.accept_transit && markedForTransit(tile, src);
        if (marked && !canFinishJump(tile, src, pass.aim, placement_budget))
        {
            ++failure_cache_hits;
            return false;
        }

        const bool compact_joint = path && path->bridge.type == fpga::CB_NODE_JOINT;
        const bool compact_pair = compact_joint && path->previous && !path->previous->previous &&
            path->previous->bridge.type == fpga::CB_NODE_JOINT;
        const int joint = compact_joint ? path->bridge.node : -1;
        const int joint2 = compact_pair ? path->previous->bridge.node : -1;
        const bool typed_path = projection || (path && !(compact_pair || (compact_joint && !path->previous)));
        if (root)
            root_tried.setBit(src);
        ++edge_checks;
        if (diagnostic)
        {
            diagnostic->edge(cursor, tile, src, joint, joint2, true);
            if (diagnostic->decisions)
            {
                auto &log = *diagnostic->decisions;
                log << "FORWARD_DEPARTURE_CHAIN state=" << cursor << " src=" << src
                    << " limit=" << limit << " reverse_chain=";
                for (auto *bridge = path; bridge; bridge = bridge->previous)
                    log << ' ' << int(bridge->bridge.type) << ':' << bridge->bridge.node;
                log << '\n';
            }
        }

        const bool needs_mapped_anchor =
            only_mapped_anchor || (docking->require_mapped_last_anchor && jump_depth == limit);
        // Nested sink routing can claim this SRC before the next target.
        // Called by visitAllForwardJumpTargets() before resolving each JUMP.
        const auto stop_targets = [&]
        {
            return stopped() || (branch_end != step.expansion_end && used() >= branch_end) ||
                   (trace_leases && tile.cb.src_busy.nodes.testBit(src));
        };
        // Enter the next Tile with the current branch and Crossbar path leased.
        // Called by visitAllForwardJumpTargets() for each physical target.
        const auto follow_target = [&](const fpga::TileJumpTarget &target)
        {
            if (projection && projection->work)
                ++projection->work->jump_targets;
            const bool joins_exact = target.tile == join_tile && target.dst_node == join_dst;
            if (direct_join_only && !joins_exact)
                return false;
            // The first direct pass already offered exact targets. Keep other
            // destinations of the same SRC available in the ordinary pass.
            if (!projection && !pass.accept_transit && root && join_tile && !path && type != fpga::CB_NODE_SRC && joins_exact != exact_join_only)
                return false;
            if ((step.terminal_only && target.tile != &tile) ||
                (check_overshoot && overshoot.rejects(pass.start, tile.coord, target.tile->coord, pass.destination) &&
                 !(allow_interior_return && !jumpOvershootsTarget(pass.start, tile.coord, pass.destination, 0) &&
                   !jumpOvershootsTarget(pass.start, target.tile->coord, pass.destination, 0))) ||
                (marked && !canGroundMarkedAnchor(*docking, *target.tile, pass.aim, placement_budget)))
                return false;
            if (report_busy && tile.cb.src_busy.nodes.testBit(src))
            {
                if (target.tile->cb.dst_busy.nodes.testBit(target.dst_node))
                    (*blocked_jump)(tile, src, *target.tile, target.dst_node);
                return false;
            }
            const size_t remaining = limit - jump_depth;
            const BackwardResolveKey key{target.tile->coord.x, target.tile->coord.y, target.dst_node};
            if (pass.pruning && !allows_target(target, key, remaining + 1, pass_cutoff))
                return false;
            if (needs_mapped_anchor && std::ranges::find(docking->terminal_tiles, target.tile) ==
                docking->terminal_tiles.end())
            {
                pass_cutoff |= !only_mapped_anchor;
                return false;
            }
            RoutePlacementBounds anchor_bounds;
            if (step.placement_bounds)
            {
                anchor_bounds = *step.placement_bounds;
                if (!anchor_bounds.narrow(pass.start, tile.coord, target.tile->coord))
                {
                    if (diagnostic && diagnostic->decisions)
                        *diagnostic->decisions << "FORWARD_PLACEMENT_BOUNDS_EMPTY state=" << cursor
                            << " src=" << src << " anchor=(" << target.tile->coord.x << ','
                            << target.tile->coord.y << ")\n";
                    return false;
                }
            }
            const auto &target_state = projection ? projection->state(*target.tile) : target.tile->cb;
            const bool revisiting = projection ? target_state.route_visits != 0
                                               : join_tile && RouteTileVisit::visits(*target.tile);
            if (revisiting)
                ++pass.reentries[target.tile];
            // A refused exact join still depends on its path after removing internal revisits.
            if (pass.pruning)
                pass.pruning->path_dependencies += size_t(revisiting) + size_t(joins_exact);
            if (diagnostic)
                diagnostic->target(cursor, src, target);
            if (target_state.dst_busy.nodes.testBit(target.dst_node) && !joins_exact)
            {
                blocked(*target.tile, "forward_target_lease",
                        {{fpga::CB_NODE_DST, target.dst_node}});
                docking->recordBlockedArrival(*target.tile, target.dst_node);
                return false;
            }

            if (type == fpga::CB_NODE_DST && target.tile == &tile &&
                target.dst_node == arrival)
                return false;
            if (pass.accept_transit)
            {
                const auto action = (*pass.accept_transit)(*target.tile, target.dst_node, jump_depth);
                if (action != SearchStep::expand)
                    return action == SearchStep::done;
            }
            if (join_tile && jump_depth == limit && !joins_exact)
            {
                // Only the exact DST can finish this pass. Keep the exit eligible at a larger depth.
                pass_cutoff = true;
                return false;
            }

            auto *landing = step.first_jump_work ? step.first_jump_work->landing : nullptr;
            auto *anchor_work = step.first_jump_work
                ? &step.first_jump_work->spent.try_emplace({src, target.tile, target.dst_node},
                    FirstJumpWork::Anchor{0, landing ? landing->per_anchor : 0}).first->second
                : nullptr;
            if (anchor_work && anchor_work->expanded >= step.first_jump_work->limit)
                return false;

            const size_t path_begin = fragments.size();
            LeaseScope leases{tile, diagnostic, *this};
            leases.lease(state.src_busy.nodes, src);
            if ((projection && type != fpga::CB_NODE_SRC) || !root || type == fpga::CB_NODE_DST)
                leases.lease(RouteEndpoints::terminalMask(state, type), arrival);
            if (type == fpga::CB_NODE_SRC)
                appendRouteEdge(fragments, tile.coord, type, arrival, target.tile->coord,
                           fpga::CB_NODE_DST, target.dst_node);
            // Keep the exact node type when the branch leaves a leased LOCAL relay.
            else if (typed_path || type == fpga::CB_NODE_JOINT ||
                     (root && engine == RouteSearchEngine::moving_destination &&
                      type == fpga::CB_NODE_LOCAL && state.local_busy.nodes.testBit(arrival)))
            {
                // Record the stack path in driver-to-sink order.
                // Called for typed Crossbar routes and recursively for every preceding bridge.
                const auto append_chain = [&](const auto &self, const CrossbarPath *step,
                                              fpga::CBNodeNameType next_type, int next_node) -> void
                {
                    if (step)
                    {
                        self(self, step->previous, step->bridge.type, step->bridge.node);
                        appendRouteEdge(fragments, tile.coord, step->bridge.type, step->bridge.node,
                                   tile.coord, next_type, next_node);
                    }
                    else
                    {
                        appendRouteEdge(fragments, tile.coord, type, arrival, tile.coord, next_type, next_node);
                        // An occupied Takeoff can already precede the root of this trace.
                        // markGraphArrivals() gives that compact JUMP the DST lease.
                        fragments.back().owns_from = !projection && !path_begin && root &&
                                                     type == fpga::CB_NODE_DST && !fork;
                    }
                };
                append_chain(append_chain, path, fpga::CB_NODE_SRC, src);
                appendRouteEdge(fragments, tile.coord, fpga::CB_NODE_SRC, src,
                           target.tile->coord, fpga::CB_NODE_DST, target.dst_node);
                fragments.back().route_jump = target.jump_node;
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
                wire.joint = joint;
                wire.joint2 = joint2;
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

            if (projection)
            {
                fragments.back().route_jump = target.jump_node;
                fragments.back().dst_wire_name = target.dst_wire;
                if (!projection->accepts_edges(path_begin))
                {
                    fragments.resize(path_begin);
                    ++pass.pruning->path_dependencies;
                    return false;
                }
            }
            if (diagnostic)
            {
                diagnostic->descend(cursor, pass.states_entered);
                diagnostic->jump(pass.aim, tile, *target.tile, cursor, src, 0, step.depth);
            }

            const size_t jump_start = used();
            const size_t jump_end = anchor_work
                ? jump_start + std::min(step.first_jump_work->limit - anchor_work->expanded,
                                        branch_end - jump_start)
                : branch_end;
            const auto dependencies = pass.pruning ? pass.pruning->path_dependencies : 0;
            // Count returns to this arrival while its descendants are on the stack.
            // Called by follow_jump() around a fixed Takeoff continuation.
            const auto returns_here = [&]() -> size_t
            {
                const auto it = pass.reentries.find(target.tile);
                return it == pass.reentries.end() ? 0 : it->second;
            };
            const size_t prior_returns = pass.pruning && !revisiting ? returns_here() : 0;
            bool jump_cutoff = false;
            const size_t before_target = pass.states_entered;
            // Alternative JOINT chains to the same anchor use the same Landing allowance.
            if (landing)
                landing->remaining = &anchor_work->landing_left;
            // Check an occupied Takeoff continuation before testing any placements beyond it.
            // Called for direct and bridged JUMPs by follow_bridge() and withTransitLeases().
            const auto advance = [&](const TracePathLeases *active_leases)
            {
                if (root && accept_first_jump && !(*accept_first_jump)(fragments))
                {
                    return false;
                }
                const ForwardStep next{.expansion_end = jump_end, .cutoff = jump_cutoff,
                    .parent = static_cast<long long>(cursor), .depth = jump_depth + 1,
                    .same_tile_depth = target.tile == &tile ? step.same_tile_depth + 1 : 1,
                    .terminal_only = step.terminal_only || marked || only_mapped_anchor,
                    .placement_bounds = step.placement_bounds ? &anchor_bounds : nullptr,
                    .share_direct_work = step.first_jump_work && step.first_jump_work->share_arrival_work,
                    .leases = active_leases, .landing_depends_on_departure = check_departure};
                return visitAllFastForward(ForwardRoute{pass, {target.tile, fpga::CB_NODE_DST, target.dst_node}, next});
            };
            // Hold each typed bridge lease in its own recursive scope.
            // Called below for a Moving departure and recursively for the remaining bridges.
            const auto follow_bridge = [&](const auto &self, const CrossbarPath *bridge,
                                           const TracePathLeases *parent_leases) -> bool
            {
                if (!bridge)
                    return advance(parent_leases);
                if (!routeSearchHasStackRoom())
                    return false;
                const auto type = bridge->bridge.type;
                const int node = bridge->bridge.node;
                auto &busy = RouteEndpoints::terminalMask(state, type);
                if (busy.testBit(node) ||
                    (type == fpga::CB_NODE_JOINT && fpga::packedInputJointReservations(tile).testBit(node)) ||
                    (type == fpga::CB_NODE_LOCAL && blockedTransitLocals(tile).testBit(node)))
                    return false;
                LeaseScope relay{tile, nullptr, *this};
                relay.lease(busy, node);
                const auto release = [&] { relay.release(); };
                const auto reacquire = [&] { return relay.reacquire(); };
                const TracePathLeases scope{parent_leases, release, reacquire};
                return self(self, bridge->previous, &scope);
            };
            const auto release = [&] { leases.release(); };
            const auto reacquire = [&] { return leases.reacquire(); };
            const TracePathLeases hop{trace_leases, release, reacquire};
            const bool joined = trace_leases ? follow_bridge(follow_bridge, path, &hop)
                : withTransitLeases(state, path, [&] { return advance(nullptr); });
            if (landing)
                landing->remaining = nullptr;
            if (anchor_work)
                anchor_work->expanded += used() - jump_start;
            if (joined)
                return true;
            // Returns to the first visit of this Tile depend only on the suffix just searched.
            if (pass.pruning && !revisiting && dependencies != pass.pruning->path_dependencies)
                pass.pruning->path_dependencies -= returns_here() - prior_returns;
            // Never reuse a refusal by a path callback or a search affected by earlier leases.
            if (pass.pruning && !joins_exact && !revisiting && !marked && !cancelled &&
                pass.states_entered != before_target && used() < jump_end &&
                dependencies == pass.pruning->path_dependencies)
                pass.pruning->failed[key] = jump_cutoff ? remaining : std::numeric_limits<size_t>::max();
            // A JUMP that spent its state allowance cannot justify increasing depth.
            const bool jump_exhausted = anchor_work && anchor_work->expanded >= step.first_jump_work->limit;
            pass_cutoff |= jump_cutoff && !jump_exhausted;
            if (jump_exhausted && extend_first_jump_work && !step.first_jump_work->limited_depth)
                step.first_jump_work->limited_depth = limit;
            if (jump_exhausted && diagnostic && diagnostic->decisions)
                *diagnostic->decisions << "FORWARD_TAKEOFF_LIMIT tile=(" << target.tile->coord.x
                    << ',' << target.tile->coord.y << ") dst=" << target.dst_node
                    << " limit=" << step.first_jump_work->limit << '\n';
            fragments.resize(path_begin);
            return false;
        };
        if (visitAllForwardJumpTargets(fpga::Device::current(), tile, src, follow_target, stop_targets))
            return true;
        pass_cutoff |= branch_end < step.expansion_end && used() == branch_end;
        if (!projection && !pass.accept_transit && !stopped() && !exact_join_only)
            recordDeadend(tile, src, step.depth, cursor);
        return stopped();
    };

    // Keep branch accounting and recursive leases in the current trace frame.
    // Called by visitAllForwardCrossbarPaths() for direct and bridged departures.
    const auto depart = [&](int src, const CrossbarPath *path, bool exact, bool more_direct)
    {
        size_t branch_end = step.expansion_end;
        if (step.share_direct_work && more_direct)
        {
            const size_t remaining = step.expansion_end - used();
            branch_end = used() + std::min(remaining, std::max(remaining / 2, pass.depth_limit - step.depth + 1));
        }
        bool depends_on_path = false;
        if (follow_jump(src, path, pass.depth_limit, step.cutoff, branch_end, exact, path ? &depends_on_path : nullptr))
            return DepartureResult::accepted;
        return depends_on_path && engine == RouteSearchEngine::trace_forward
            ? DepartureResult::change_path : DepartureResult::rejected;
    };
    // Test a reached LOCAL within the same STEP.
    // Called by visitAllForwardCrossbarPaths() when a local terminal is eligible.
    const auto terminal = [&](int local)
    {
        return tryLocalTerminal(tile, type, arrival, local, step.terminal_only, cursor, net_budget,
                                {pass.depth_limit - step.depth, &step.cutoff});
    };
    std::optional<absl::FunctionRef<bool(int)>> visit_terminal;
    if (probe_local_terminal)
        visit_terminal.emplace(terminal);
    // Skip an indirect exit when every physical target is already excluded.
    // Called by visitAllForwardCrossbarPaths() for projected routes.
    const auto allow_bridge = [&](int src)
    {
        // Check projected reachability before searching for a relay to this SRC.
        // Called by visitAllForwardJumpTargets() for each resolved JUMP.
        const auto usable = [&](const fpga::TileJumpTarget &target)
        {
            if (overshoot.rejects(pass.start, tile.coord, target.tile->coord, pass.destination))
                return false;
            // Reserve one depth for the first relay before building the Crossbar path.
            const BackwardResolveKey key{target.tile->coord.x, target.tile->coord.y, target.dst_node};
            return allows_target(target, key, pass.depth_limit - step.depth, step.cutoff);
        };
        if (visitAllForwardJumpTargets(fpga::Device::current(), tile, src, usable, stopped))
            return true;
        if (projection->work)
            ++projection->work->skipped_bridged_exits;
        return false;
    };
    std::optional<absl::FunctionRef<bool(int)>> filter;
    if (projection)
        filter.emplace(allow_bridge);
    // Try direct departures and terminals before reading reservations for reachable relays.
    // Called by visitAllFastForward() with the current heading, leases and departure callback.
    const auto visitAllForwardCrossbarPaths = [&]
    {
        const auto &cb_type = *tile.cb_type;
        const auto &excluded = root ? root_exclusions : empty_mask;
        const bool exact_first = !projection && !pass.accept_transit && root && join_tile;
        const auto *view = projection ? &state : nullptr;
        const LocalSearchDepth depth{pass.depth_limit - step.depth, &step.cutoff};
        const auto masks = forwardSearchMasks(cb_type, from.type, from.node);
        // Rank exits by a short physical connection without excluding unobserved paths.
        // Called by direct() and visitAllForwardTransit() for the first state of an exact Takeoff join.
        const auto preferred_source = [&](const NodeMask &sources) -> int
        {
            if (!join_tile || projection || pass.accept_transit || direct_join_only ||
                pass.states_entered != 1 || stopped() || used() >= step.expansion_end)
                return -1;
            int count = 0;
            sources.for_each_set_bit([&](int) { return ++count == 2; });
            if (count < 2)
                return -1;

            struct Arrival
            {
                fpga::Tile *tile;
                int dst;
                int first_src;
            };
            std::deque<Arrival> queue;
            std::unordered_set<BackwardResolveKey, BackwardResolveKeyHash> seen;
            const size_t allowance = std::min<size_t>(step.expansion_end - used(),
                                                      route_detail::fixed_trace_budget);
            int preferred = -1;
            // Keep the first departure associated with each distinct physical arrival.
            // Called by preferred_source() for the initial exits and each queued DST.
            const auto inspect = [&](fpga::Tile &at, int src, int first_src)
            {
                return visitAllForwardJumpTargets(fpga::Device::current(), at, src,
                    [&](const fpga::TileJumpTarget &target)
                    {
                        if (target.tile == join_tile && target.dst_node == join_dst)
                        {
                            preferred = first_src;
                            return true;
                        }
                        if (!target.tile || !target.tile->cb_type || seen.size() >= allowance)
                            return false;
                        const BackwardResolveKey key{target.tile->coord.x, target.tile->coord.y, target.dst_node};
                        if (seen.insert(key).second)
                            queue.push_back({target.tile, target.dst_node, first_src});
                        return false;
                    }, stopped);
            };
            visitAllSourcesByAngle(cb_type, angle, sources,
                [&](int src) { return inspect(tile, src, src); }, stopped);
            while (preferred < 0 && !queue.empty() && !stopped())
            {
                const auto at = queue.front();
                queue.pop_front();
                at.tile->cb_type->ensureDerivedMasks();
                const auto exits = forwardSearchMasks(*at.tile->cb_type, fpga::CB_NODE_DST, at.dst).sources;
                exits.for_each_set_bit([&](int src)
                {
                    return stopped() || inspect(*at.tile, src, at.first_src);
                });
            }
            return preferred;
        };

        // Offer other physical targets of the exact SRC during the ordinary pass.
        // Called by visitAllForwardCrossbarPaths() for exact and general departures.
        const auto direct = [&](bool exact)
        {
            auto sources = masks.sources & ~excluded_sources & ~excluded;
            const int preferred = exact ? -1 : preferred_source(sources);
            if (preferred >= 0)
            {
                sources.clearBit(preferred);
                const bool more = step.share_direct_work && sources != empty_mask;
                if (depart(preferred, nullptr, false, more) == DepartureResult::accepted)
                    return true;
                if (stopped())
                    return false;
            }
            return visitAllSourcesByAngle(cb_type, angle, sources, [&](int src)
            {
                if (step.share_direct_work)
                    sources.clearBit(src);
                const bool more = step.share_direct_work && sources != empty_mask;
                return depart(src, nullptr, exact, more) == DepartureResult::accepted;
            }, stopped);
        };
        if (from.type == fpga::CB_NODE_SRC)
        {
            if (!stopped() && depart(from.node, nullptr, false, false) == DepartureResult::accepted)
                return true;
        }
        else if ((exact_first && direct(true)) || direct(false))
            return true;
        if (only_mapped_anchor || stopped())
            return false;
        bool terminal_accepted = false;
        if (visit_terminal && visitAllSearchNodes(cb_type, fpga::CB_NODE_LOCAL,
                masks.locals & ~(tile.cb.local_busy.nodes | tile.pin_state.leased_nodes),
                [&](int local)
                {
                    if (stopped())
                        return true;
                    terminal_accepted = (from.type != fpga::CB_NODE_LOCAL || from.node != local) && (*visit_terminal)(local);
                    return terminal_accepted;
                }))
            return terminal_accepted;
        if (cb_type.dst_by_src.values.empty() || (masks.locals == empty_mask && masks.joints == empty_mask))
            return false;
        return visitAllForwardTransit(cb_type, angle, from.type, from.node, blockedTransitLocals(tile, view),
            state.joint_busy.nodes | fpga::packedInputJointReservations(tile), excluded_sources | excluded,
            // Exclude one conflicting relay only when a Landing depended on that path.
            // Called by visitAllLocalForward() through the bridged departure search.
            // Each relay exclusion can expose a different internal path to the same SRC.
            [&](int src, const CrossbarPath *path)
            {
                const auto result = depart(src, path, false, false);
                if (result != DepartureResult::change_path)
                    return result == DepartureResult::accepted;
                for (auto *relay = path; relay && !stopped(); relay = relay->previous)
                {
                    auto locals = blockedTransitLocals(tile, view);
                    auto joints = state.joint_busy.nodes | fpga::packedInputJointReservations(tile);
                    (relay->bridge.type == fpga::CB_NODE_LOCAL ? locals : joints).setBit(relay->bridge.node);
                    // Recheck only this departure when Landing rejected a particular relay chain.
                    // Called by visitAllLocalForward() with the conflicting relay excluded.
                    const auto exact = [&](const NodeMask &exits, absl::FunctionRef<bool(int)> follow)
                    {
                        return !stopped() && exits.testBit(src) && follow(src);
                    };
                    if (visitAllLocalForward(ForwardRelays{cb_type, from.type, from.node, locals, joints, exact,
                            [&](int exit, const CrossbarPath *alternative)
                            {
                                return depart(exit, alternative, false, false) == DepartureResult::accepted;
                            }, stopped, depth}))
                        return true;
                }
                return false;
            }, stopped, CrossbarTransit::bridged, filter, depth, preferred_source);
    };
    if (visitAllForwardCrossbarPaths())
        return pass.accept_transit || success;
    // A dedicated link can start at a relay beyond the arrival LOCAL.
    // Called by visitAllFastForward() before the fixed-terminal walk.
    // Each successor has different onward arcs and physical neighbors.
    const auto can_reach_link = [&]
    {
        if (tile.cb_type->local_by_local.values.empty())
            return false;
        // Exclude links for other neighboring Tile types.
        // Called by can_reach_link() for the current LOCAL and leaf successors.
        const auto linked = [&](int local)
        {
            return fpga::Device::current().visitLocalTargets(tile, local,
                [](const fpga::TileLocalTarget &) { return true; });
        };
        if (linked(arrival))
            return true;
        const auto links = forwardSearchMasks(*tile.cb_type, type, arrival);
        return links.joints != empty_mask || links.locals.for_each_set_bit([&](int local)
        {
            const auto next = forwardSearchMasks(*tile.cb_type, fpga::CB_NODE_LOCAL, local);
            return next.locals != empty_mask || next.joints != empty_mask || linked(local);
        });
    };
    if (type == fpga::CB_NODE_LOCAL && fixed_target && !join_tile && !trace_leases &&
        !projection && !pass.accept_transit && !step.terminal_only && docking->hasLocalTerminal() && !stopped() &&
        can_reach_link())
    {
        // Direct departures and ordinary terminals have already had their turn.
        // Offer each remote terminal while the dedicated link is still on the stack.
        // Called by visitAllDedicatedOutputs() inside the forward trace.
        const auto enter = [&](const LocalNodePath &path)
        {
            const auto &node = path.node;
            if (!path.parent)
                return SearchStep::expand;
            ++expanded;
            countRouteSearchExpansion(engine);
            if (node.type != fpga::CB_NODE_LOCAL)
                return SearchStep::expand;
            if (node.tile != &tile && std::ranges::contains(docking->terminal_tiles, node.tile) &&
                (!step.placement_bounds || step.placement_bounds->contains(node.tile->coord)))
            {
                const auto before = fragments.size();
                RouteEndpoints::appendLocalEndpointEdges(path, LocalSearchDirection::output, fragments);
                // The terminal may extend the path inside the target Crossbar.
                // Called by withEndpointPathLeases() while all earlier nodes are held.
                const auto finish = [&]
                {
                    return visitLanding({*docking, fragments}, LandingArrival{*node.tile, node.type, node.node},
                        {.budget = net_budget, .depth = {pass.depth_limit - (step.depth - 1) - (path.size - 1), &step.cutoff}});
                };
                if (withEndpointPathLeases(*path.parent, finish))
                    return SearchStep::done;
                fragments.resize(before);
            }
            return inputLocalReserved(*node.tile, node.node) ? SearchStep::stop : SearchStep::expand;
        };
        // Admit free dedicated relays within the trace's overshoot limits.
        // Called by visitAllLocalPaths() before descending to a JOINT or LOCAL.
        const auto available = [&](const LocalNodePath &path, const LocalSearchNode &node)
        {
            if (stopped() || used() >= step.expansion_end)
                return false;
            auto &next = *node.tile;
            if (path.node.tile != node.tile &&
                overshoot.rejects(pass.start, path.node.tile->coord, next.coord, pass.destination))
                return false;
            if (node.type == fpga::CB_NODE_LOCAL)
                return !next.cb.local_busy.nodes.testBit(node.node) && !next.isPinNodeLeased(node.node);
            return node.type == fpga::CB_NODE_JOINT && !next.cb.joint_busy.nodes.testBit(node.node) &&
                   !inputJointReserved(next, node.node);
        };
        const LocalPathSearch links{.enter = enter, .available = available,
            .exhausted = [](const LocalNodePath &) {}, .count_root = false, .stopped = stopped,
            .depth = {pass.depth_limit - (step.depth - 1), &step.cutoff}};
        const auto before = fragments.size();
        if (visitAllDedicatedOutputs(fpga::Device::current(), std::numeric_limits<int>::max(), links,
                              {{&tile, type, arrival}, nullptr}, *net_budget))
            return success = true;
        fragments.resize(before);
    }
    if (!success && !stopped())
        rememberExhaustion(tile.coord, type, arrival, step.depth);
    cancelled = cancelled || RouteSearchBudget::timedOut(net_budget);
    return success;
}


} // namespace pnr
