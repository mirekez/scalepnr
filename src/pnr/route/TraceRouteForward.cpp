#include "ForwardPruning.h"
#include "FastSearch.h"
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
// Share the forward deadline and state allowance across short Takeoffs, STEP passes and placement continuations.
// Called by searchReplacementPath(), searchFreeTakeoffAnchor(), routeForwardToPlacement(), traceFixedConnection(), traceMovingConnection() and Forward replay tests.
bool TraceRouteForward::run(fpga::Tile *tile, fpga::CBNodeNameType type,
                            int node, fpga::Coord aim, size_t prefix_size,
                            bool share_arrival_visit, size_t first_jump_work,
                            const fpga::Coord *forward_origin,
                            TakeoffLandingBudget *takeoff_landing, bool *hop_cutoff)
{
    assert(docking);
    success = cancelled = budget_exhausted = timed_out = false;
    expansions_used = expanded = edge_checks = failed_states = failure_cache_hits = 0;
    tile_visit_rejects = snapshot_lookup_checks = 0;
    root_tried = {};
    partial_anchor = {-1, -1};
    partial_dst = -1;
    partial_distance = std::numeric_limits<size_t>::max();
    exhausted_hop = {};
    if (partial_prefix)
        partial_prefix->clear();
    if (!projection)
        fragments.clear();
    size_t states_entered = 0;
    if (diagnostic)
        diagnostic->begin_anchor(tile, type, node, prefix_size);
    if (!tile || !tile->cb_type || node < 0 || node >= CB_MAX_NODES ||
        (!projection && type == fpga::CB_NODE_DST && prefix_size == 0 &&
         !tile->cb.dst_busy.nodes.testBit(node)))
        return false;

    std::optional<RouteSearchBudget> root_budget;
    auto &budget = projection ? projection->budget : root_budget.emplace(join_tile ? "fastSearchTakeoff" :
        engine == RouteSearchEngine::moving_destination ? "fastSearchMovingDestination" : "fastSearchForward", max_expansions);
    ReentryCounts reentries;
    FirstJumpWork first_jumps{first_jump_work, takeoff_landing, {}};
    bool cutoff = false;
    const fpga::Coord destination = docking->fixed_sink_position.value_or(
        docking->terminal_tiles.size() == 1 ? docking->terminal_tiles.front()->coord : aim);
    fpga::Coord depth_target = destination;
    const auto &device = fpga::Device::current();
    const int last_x = device.size_width - 1;
    const int last_y = device.size_height - 1;
    if (depth_target.x < 0 || depth_target.y < 0)
    {
        depth_target = {tile->coord.x <= last_x / 2 ? last_x : 0,
                        tile->coord.y <= last_y / 2 ? last_y : 0};
    }
    RoutePlacementBounds all_placements{{0, 0}, {last_x, last_y}};
    if (docking->placement_extent)
    {
        const auto &extent = *docking->placement_extent;
        all_placements = {{extent.x.a, extent.y.a}, {extent.x.b, extent.y.b}};
    }
    const auto *placement_bounds = docking->placement_allowed && docking->terminal_tiles.empty()
        ? &all_placements : nullptr;
    // A suffix from an occupied Takeoff already crossed its first JUMP.
    if (placement_bounds && forward_origin &&
        !all_placements.narrow(*forward_origin, *forward_origin, tile->coord))
        return false;

    const size_t hop_step = fastSearchStep(tile->coord, depth_target);
    const size_t limit = std::min(max_hops, 10 * hop_step);
    assert(!share_arrival_visit || RouteTileVisit::visits(*tile) != 0);
    std::optional<ForwardPruning> pruning;
    // Start a forward pass with the same root budget and active arrival.
    // Called at each hop limit for a Takeoff join, placement scan or fixed target searched forward.
    const auto trace_root = [&](size_t depth_limit, bool &reached_limit, size_t expansion_end = 0)
    {
        const ForwardPass pass{forward_origin ? *forward_origin : tile->coord, aim, depth_target,
                               budget, depth_limit, states_entered, reentries, pruning ? &*pruning : nullptr};
        const ForwardStep root{.expansion_end = expansion_end ? expansion_end : max_expansions,
                               .cutoff = reached_limit,
                               .same_tile_depth = share_arrival_visit ? 2u : 1u,
                               .first_jump_work = first_jumps.limit ? &first_jumps : nullptr,
                               .placement_bounds = placement_bounds};
        return fastForwardSearch(ForwardRoute{pass, {tile, type, node}, root});
    };
    constexpr size_t short_takeoff_hops = 2;
    // Keep the held-sink bounds when guiding adjacent exact joins in the wider corridor.
    const bool short_takeoff = !projection && join_tile && limit > short_takeoff_hops &&
        (hop_step > short_takeoff_hops || join_tile == tile ||
         !overshoot.held_sink || *overshoot.held_sink == join_tile->coord ||
         overshoot.tiles == held_route_overshoot_tiles);
    const bool short_placed_takeoff = takeoff_landing && limit > short_takeoff_hops;
    const bool short_takeoff_pass = short_takeoff || short_placed_takeoff;
    if (short_takeoff_pass)
        trace_root(short_takeoff_hops, cutoff);
    if (short_placed_takeoff && cutoff && !success && !cancelled && first_jumps.limit != 0)
    {
        // Check short routes from every driver anchor before a deep pass on the first one.
        // Expansions spent in this pass still count against that anchor's full allowance.
        const size_t full_anchor_work = first_jumps.limit;
        const size_t short_anchor_work = std::min(full_anchor_work, route_detail::fixed_trace_budget);
        constexpr size_t first_placed_hops = 4;
        const size_t short_depth = std::min(limit, hop_step);
        first_jumps.limit = short_depth > first_placed_hops
            ? std::max<size_t>(1, short_anchor_work / 2) : short_anchor_work;
        first_jumps.share_arrival_work = true;
        bool placed_probe_cutoff = false;
        trace_root(std::min(short_depth, first_placed_hops), placed_probe_cutoff);
        if (!success && !cancelled && short_depth > first_placed_hops)
        {
            first_jumps.limit = short_anchor_work;
            trace_root(short_depth, placed_probe_cutoff);
        }
        first_jumps.share_arrival_work = false;
        first_jumps.limit = full_anchor_work;
    }
    const bool short_join_cutoff = short_takeoff && !success && cutoff && !cancelled &&
        join_incoming && join_incoming->completeTopology();
    constexpr size_t component_limit = 64;
    // Moving checks all mapped outputs together. A single-hop work share
    // should go to its own trace instead of a reverse probe at every arrival.
    if (short_join_cutoff && !join_component_checked &&
        max_expansions > route_detail::full_search_states_per_hop &&
        budget.states_left >= component_limit)
    {
        const std::array starts{RouteStartNode{tile, node, type}};
        NodeMask target;
        target.setBit(join_dst);
        size_t work_left = component_limit;
        const bool possible = fastSearchCanReachStart(*join_incoming, *join_tile,
            fpga::CB_NODE_DST, target, starts, work_left,
            [&] { return RouteSearchBudget::expired(&budget) || docking->searchStopped(); });
        budget.states_left -= component_limit - work_left;
        if (diagnostic && diagnostic->decisions)
            *diagnostic->decisions << "FORWARD_JOIN_COMPONENT states=" << component_limit - work_left
                << " possible=" << possible << '\n';
        cutoff = possible;
    }
    if (short_join_cutoff && cutoff)
    {
        const bool measured = device.reverse_topology_ready && device.jumps_stay_on_routing_tiles &&
            fpga::Device::current().routeTile(*tile) == tile;
        constexpr int unlimited = std::numeric_limits<int>::max();
        // A unique incoming JUMP requires reaching its SRC before crossing to the exact DST.
        const auto &incoming = join_tile->cb_type->src_by_dst.get(join_dst);
        const bool unique = measured && incoming.size() == 1;
        const auto goal = unique ? join_tile->coord + incoming.front().delta : join_tile->coord;
        const auto span = measured ? device.maximum_jump_span : fpga::Coord{unlimited, unlimited};
        pruning.emplace(JumpDistance{goal, span}, unique ? int(incoming.front().node) : -1);
    }
    if (short_takeoff && !success && cutoff && !cancelled)
    {
        // A short turn can reach the exact DST before the preferred corridor
        // fans out. All short passes share one allowance, including local relays.
        const size_t short_work = std::min(budget.states_left / 2, route_detail::fixed_trace_budget);
        const size_t short_end = max_expansions - budget.states_left + short_work;
        const size_t first_step = std::min(hop_step, limit);
        constexpr size_t short_takeoff_limit = 6;
        for (size_t depth = short_takeoff_hops + 1; depth <= short_takeoff_limit && depth < first_step; ++depth)
        {
            if (success || cancelled || max_expansions - budget.states_left >= short_end)
                break;
            trace_root(depth, cutoff, short_end);
        }
    }
    bool deepen = !short_takeoff_pass || cutoff;
    if (projection)
    {
        pruning.emplace(projection->distance, -1);
        if (tile->coord == destination)
            trace_root(0, cutoff);
        if (!success && !cancelled && projection->first_depth < std::min(hop_step, limit))
        {
            cutoff = false;
            trace_root(projection->first_depth, cutoff);
            deepen = cutoff;
        }
    }
    if (!success && !cancelled && deepen)
    {
        // Check short replacement Landings before doubling the first STEP and run each depth once.
        // Called by iterativeFastSearch() for Forward, placement and exact Takeoff passes.
        const auto trace_deeper = [&](size_t hops, bool &reached_limit)
        {
            if (short_takeoff && hops <= short_takeoff_hops)
            {
                reached_limit = true;
                return false;
            }
            // A short detour past the first STEP can reach a replacement Landing
            // before the doubled depth spends all remaining work on one departure.
            if (projection && !join_tile && hops <= 2 * hop_step &&
                hop_step + projection->first_depth < hops && states_entered < budget.states_left)
            {
                bool short_cutoff = false;
                if (trace_root(hop_step + projection->first_depth, short_cutoff))
                    return true;
                if (!short_cutoff || cancelled || projection->stopped())
                    return false;
            }
            const bool found = trace_root(hops, reached_limit);
            if (hop_cutoff && hops == max_hops)
                *hop_cutoff |= reached_limit;
            return found;
        };
        // Keep one timer across all STEP passes for this start.
        // Called by both placement and fixed endpoint searches in run().
        const auto stop_depths = [&]
        {
            return cancelled || RouteSearchBudget::expired(&budget) || (projection && projection->stopped());
        };
        const bool check_nearby_placements = placement_bounds && engine == RouteSearchEngine::moving_destination &&
            max_expansions > route_detail::initial_moving_placement_states &&
            !withinSearchWindow(tile->coord, depth_target, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
        // Start or resume STEP while preserving the nearby depths available to Moving.
        // Called for the bounded first-JUMP pass and its continuation within this root.
        const auto trace_steps = [&](size_t depth)
        {
            if (check_nearby_placements)
                route_detail::searchPlacementByStep(tile->coord, depth_target, limit, trace_deeper, stop_depths,
                    depth >= hop_step ? depth : 0, std::max(size_t{1}, depth));
            else
                iterativeFastSearch(tile->coord, depth_target, limit, trace_deeper, stop_depths, depth);
        };
        trace_steps(0);
        if (extend_first_jump_work && first_jumps.limited_depth && !success &&
            budget.states_left && !stop_depths())
        {
            if (diagnostic && diagnostic->decisions)
                *diagnostic->decisions << "FORWARD_TAKEOFF_EXTEND depth=" << first_jumps.limited_depth
                    << " consumed=" << max_expansions - budget.states_left << " limit=" << max_expansions << '\n';
            first_jumps.limit = 0;
            const size_t resume = first_jumps.limited_depth;
            const size_t previous = (resume - 1) / hop_step * hop_step;
            // A Landing one JOINT beyond the previous STEP can disappear behind
            // a much deeper branch when the first JUMP loses its work limit.
            // Use the short placement depths still missing from this root.
            if (placement_bounds && engine == RouteSearchEngine::moving_destination &&
                previous && previous < 10 && previous + 1 < resume)
                iterativeFastSearch(tile->coord, tile->coord, resume - 1, trace_deeper,
                                    stop_depths, previous + 1);
            if (!success && !stop_depths())
                trace_steps(resume);
        }
    }
    if (!success && !cancelled && !budget.states_left)
        budget_exhausted = cancelled = true;
    expansions_used = max_expansions - budget.states_left;
    // The folded sink completed before this root unwound. Only the connection deadline still applies.
    timed_out = RouteSearchBudget::expired(docking->commit_reached_sink && success ? nullptr : &budget);
    if (timed_out)
    {
        success = false;
        cancelled = docking->searchStopped() || InputRepairBudget::stopped();
        budget_exhausted = false;
    }

    if (timed_out)
    {
        if (!projection)
            fragments.clear();
        if (partial_prefix)
            partial_prefix->clear();
        partial_anchor = {-1, -1};
        partial_dst = -1;
    }

    if (diagnostic)
        diagnostic->finish_anchor(states_entered, *this);
    return success;
}

// Ask the caller for bounded Landing from a reached endpoint-window candidate.
// Called by TraceRouteForward::fastForwardSearch().
// Accept the endpoint-window Landing only while the root search has time.
// Called by TraceRouteForward::fastForwardSearch().
RouteEndpoints::ApproachResult TraceRouteForward::finishApproach(
    fpga::Tile &tile, fpga::CBNodeNameType type, int node,
    bool terminal_only, size_t cursor, RouteSearchBudget *budget)
{
    using Result = RouteEndpoints::ApproachResult;
    if (!docking->approach || terminal_only || budget_exhausted)
        return Result::continue_trace;
    const size_t before_landing = fragments.size();
    const auto result = [&]
    {
        const RouteSearchBudget::Pause pause{budget};
        return docking->approach(tile, type, node, fragments);
    }();
    if (RouteSearchBudget::expired(budget))
    {
        fragments.resize(before_landing);
        cancelled = true;
        return Result::continue_trace;
    }
    if (result == Result::connected)
    {
        success = true;
        if (diagnostic)
            diagnostic->grounded(cursor, type == fpga::CB_NODE_LOCAL);
    }
    return result;
}

// Try this one LOCAL as an endpoint, leaving combinatorial completion to RouteEndpoints.
// Called by TraceRouteForward::fastForwardSearch().
bool TraceRouteForward::tryLocalTerminal(fpga::Tile &tile,
                                         fpga::CBNodeNameType arrival_type,
                                         int arrival, int local,
                                         bool terminal_only, size_t cursor, RouteSearchBudget *budget,
                                         LocalSearchDepth depth)
{
    if (!docking->hasLocalTerminal())
        return false;
    const size_t path_begin = fragments.size();
    LeaseScope leases{tile, diagnostic, *this};
    const bool owns_arrival = cursor == 0 && arrival_type == fpga::CB_NODE_DST &&
                              !tile.cb.dst_busy.nodes.testBit(arrival);
    leases.lease(RouteEndpoints::terminalMask(tile.cb, arrival_type), arrival);
    appendRouteEdge(fragments, tile.coord, arrival_type, arrival, tile.coord,
               fpga::CB_NODE_LOCAL, local);
    fragments.back().owns_from = owns_arrival;
    if (diagnostic && !tile.cb.local_busy.nodes.testBit(local))
        diagnostic->before_probe(fpga::CB_NODE_LOCAL, true);
    if (visitLanding({*docking, fragments},
                     LandingArrival{.tile = tile, .type = fpga::CB_NODE_LOCAL, .node = local,
                                    .terminal_only = terminal_only},
                     {.budget = budget, .depth = depth}) && !RouteSearchBudget::expired(budget))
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
// Called by TraceRouteForward::fastForwardSearch().
void TraceRouteForward::blocked(
    fpga::Tile &tile, const char *reason,
    std::initializer_list<std::pair<fpga::CBNodeNameType, int>> nodes)
{
    if (diagnostic)
        diagnostic->blocker(tile, reason, nodes, *this);
}

// Give each forward root fresh counters and report the work across all anchors.
// Called by RouteDesign::sinkMoving() and traceMovingConnection(), with calls in
// 2.3_trace_forward_moving_destination.cpp, 7.0_moving_destination_find_branch.cpp,
// 7.1_moving_destination_find_place.cpp, backwards_resolve.cpp and moving_test.cpp.
//
// Trace candidate starts within one expansion allowance and a per-path hop limit.
// Divide the connection's Forward work among its starts and apply each start's own limit.
// Called by RouteDesign::sinkMoving(), traceMovingConnectionImpl(), try_held_cut() and Forward routing fixtures.
TraceRouteForward
routeForwardToPlacement(const RouteStartNodes &starts,
                        const RouteEndpoints &docking, size_t max_expansions,
                        std::ostream *decisions,
                        const RouteDiagnostic::Observer &observe,
                        fpga::Coord aim, std::ostream *audit,
                        RouteDiagnostic::DeadendReplay *deadend_replay,
                        const std::function<size_t(size_t)> &prefix_size,
                        RouteSearchEngine engine, size_t max_hops,
                        bool share_expansions, size_t first_jump_work,
                        const std::function<size_t(size_t, size_t)> &prepare_anchor,
                        TakeoffLandingBudget *takeoff_landing, bool extend_first_jump_work,
                        const TraceRouteForward::BlockedJump *blocked_jump, bool held_endpoints)
{
    TraceRouteForward trace;
    trace.docking = &docking;
    trace.engine = engine;
    trace.extend_first_jump_work = extend_first_jump_work;
    trace.blocked_jump = blocked_jump;
    trace.allow_interior_return = held_endpoints;
    if (held_endpoints)
        trace.overshoot.tiles = held_route_overshoot_tiles;
    const size_t expansion_limit =
        max_expansions ? max_expansions : trace.max_expansions;
    trace.max_hops = max_hops;
    RouteDiagnostic diagnostic;
    diagnostic.decisions = decisions;
    diagnostic.audit = audit;
    diagnostic.deadend_replay = deadend_replay;
    diagnostic.observer = observe ? &observe : nullptr;
    trace.diagnostic = &diagnostic;
    size_t total_expanded = 0;
    size_t total_expansions_used = 0;
    size_t total_edge_checks = 0;
    size_t total_failed_states = 0;
    size_t total_failure_cache_hits = 0;
    size_t total_tile_visit_rejects = 0;
    size_t total_snapshot_lookup_checks = 0;
    bool timed_out = false;
    // Each candidate starts one atomic forward trace for this connection.
    for (size_t i = 0; i < starts.size(); ++i)
    {
        const size_t anchor_limit = share_expansions
            ? std::max<size_t>(1, (expansion_limit - total_expansions_used) / (starts.size() - i))
            : expansion_limit;
        trace.max_expansions = prepare_anchor ? prepare_anchor(i, anchor_limit) : anchor_limit;
        if (trace.max_expansions == 0)
            continue;
        diagnostic.attempt(i);
        const auto [tile, node, type] = starts[i];
        trace.anchor = i;
        trace.run(tile, type, node, aim, prefix_size ? prefix_size(i) : 0, false,
                  first_jump_work, nullptr, takeoff_landing);
        total_expansions_used += trace.expansions_used;
        total_expanded += trace.expanded;
        total_edge_checks += trace.edge_checks;
        total_failed_states += trace.failed_states;
        total_failure_cache_hits += trace.failure_cache_hits;
        total_tile_visit_rejects += trace.tile_visit_rejects;
        total_snapshot_lookup_checks += trace.snapshot_lookup_checks;
        timed_out |= trace.timed_out;
        if (trace.success || (trace.cancelled && !trace.budget_exhausted))
            break;
        if (share_expansions && total_expansions_used >= expansion_limit)
        {
            trace.cancelled = trace.budget_exhausted = true;
            break;
        }
        if (InputRepairBudget::stopped() || docking.searchStopped())
        {
            trace.cancelled = true;
            break;
        }
        trace.cancelled = false;
    }

    trace.timed_out = timed_out && !trace.success;
    trace.expanded = total_expanded;
    trace.expansions_used = total_expansions_used;
    trace.edge_checks = total_edge_checks;
    trace.failed_states = total_failed_states;
    trace.failure_cache_hits = total_failure_cache_hits;
    trace.tile_visit_rejects = total_tile_visit_rejects;
    trace.snapshot_lookup_checks = total_snapshot_lookup_checks;
    trace.max_expansions = expansion_limit;
    trace.docking = nullptr;
    trace.diagnostic = nullptr;
    trace.blocked_jump = nullptr;
    return trace;
}

} // namespace pnr
