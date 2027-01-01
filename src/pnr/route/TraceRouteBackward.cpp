#include "TraceRouteBackward.h"
#include "FastSearchTree.h"
#include "RouteDiagnostic.h"
#include "Device.h"
#include "RouteEndpoints.h"
#include "RouteLanding.h"
#include "InputRepairBudget.h"
#include "RoutePreemption.h"
#include "RouteSearchBudget.h"
#include "RouteSearchStack.h"
#include "RouteTaskTiming.h"
#include "RouteTileVisit.h"
#include "TraceRouteCommon.h"
#include "on_return.h"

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

namespace
{
constexpr int ROUTE_POS_TRANSIT = 1;

// Identify persistent reverse marks in focused routing failure reproductions.
// Called by TraceRouteBackward::markDeadend().
void logBackwardDeadend(const fpga::Tile &tile, int dst)
{
    if (std::getenv("SCALEPNR_DEBUG_BACKWARD_DEADEND"))
        std::fprintf(stderr, "BACKWARD_DEADEND tile=(%d,%d) dst=%d\n",
                     tile.coord.x, tile.coord.y, dst);
}

// Detect when a Landing can leave the sink Crossbar through resolved LOCAL links.
// Called by TraceRouteBackward::visitBackward() when choosing the scope of STEP depth ordering.
bool hasExternalLanding(const RouteEndpoints &endpoints, fpga::Tile &sink, const NodeMask &pins,
                          const NodeMask &reserved_joints, const BackwardResolveIndex &index)
{
    using namespace fpga;
    const auto &incoming = index.incomingLocals();
    if (incoming.empty())
        return false;
    std::array<NodeMask, CB_NODE_DST + 1> visited;
    // Check the live LOCAL leases and whether this pin belongs to a different packed input.
    // Called by the sink Crossbar walk and its incoming LOCAL link check.
    const auto free_local = [&](Tile &tile, int local)
    {
        return !endpoints.driverState(tile).local_busy.nodes.testBit(local) &&
            !tile.isPinNodeLeased(local) &&
            ((&tile == &sink && pins.testBit(local)) || !inputLocalReserved(tile, local));
    };
    // Follow resolved LOCAL links that also begin in this Crossbar.
    // Called for each mapped pin and recursively for a linked LOCAL.
    const auto follow = [&](const auto &self, int pin) -> bool
    {
        const auto enter = [&](CBNodeNameType type, int node)
        {
            auto &seen = visited[type];
            if (seen.testBit(node) || !routeSearchHasStackRoom())
                return SearchStep::stop;
            seen.setBit(node);
            if ((type == CB_NODE_LOCAL && !free_local(sink, node)) ||
                (type != CB_NODE_LOCAL && RouteEndpoints::terminalMask(sink, type).testBit(node)) ||
                (type == CB_NODE_JOINT && reserved_joints.testBit(node)))
                return SearchStep::stop;
            if (visitAllIncomingLocalLinks(index, sink.coord, type, node, [&](const LocalSearchNode &source)
                {
                    return source.tile == &sink ? self(self, source.node) : free_local(*source.tile, source.node);
                }))
                return SearchStep::done;
            return SearchStep::expand;
        };
        return visitAllLocalNodes(*sink.cb_type, LocalSearchDirection::input, CB_NODE_LOCAL, pin, enter);
    };
    return visitAllSearchNodes(*sink.cb_type, CB_NODE_LOCAL, pins, [&](int pin) { return follow(follow, pin); });
}

} // namespace

// Read the immutable direction views prepared for a reverse hop.
// Called by TraceRouteBackward::visitAllFastBackward().
const DirectionMasks *TraceRouteBackward::backwardDirections(
    const BackwardResolveIndex &index, const fpga::Tile &tile)
{
    return index.incomingDirections(tile);
}

// Borrow the loaded incoming JUMPs, or use the index for bounded and synthetic topology.
// Called by isDeadend(), markDeadend(), visitAllFastBackward(), tryBlockedTakeoff(), endpoint joins and replacement search.
BackwardIncoming
TraceRouteBackward::incomingJumps(const BackwardResolveIndex &index,
                                   const fpga::Tile &arrival, int dst)
{
    if (index.device && arrival.cb_type)
    {
        return {.jumps = arrival.cb_type->src_by_dst.get(dst), .arrival = arrival.coord,
                .device = index.device,
                .tile_at = [](fpga::Device *device, fpga::Coord at) { return device->getTile(at.x, at.y); }};
    }
    return {.indexed_sources = indexedBackwardSources(index, {arrival.coord.x, arrival.coord.y, dst}),
            .arrival = arrival.coord};
}

// Read direct inverse masks already prepared for this immutable CB type.
// Called by TraceRouteBackward::visitAllFastBackward().
const BackwardCrossbarMasks *
TraceRouteBackward::reverseMasks(const BackwardResolveIndex &index,
                      const fpga::CBType &type)
{
    return index.reverseMasks(type);
}

// Check predecessor Tiles in stored order using the loaded row or the fixture index.
// Called by TraceRouteBackward::isDeadend() and TraceRouteBackward::markDeadend().
// Each JUMP resolves to a Tile with its own coordinates and persistent deadend mask.
static bool anyIncomingTile(const BackwardIncoming &incoming, auto matches)
{
    for (const auto &jump : incoming.jumps)
    {
        auto *tile = incoming.device->getTile(incoming.arrival + jump.delta);
        if (tile && tile->cb_type && matches(*tile))
            return true;
    }
    for (const auto &source : incoming.indexed_sources)
        if (source.tile && source.tile->cb_type && matches(*source.tile))
            return true;
    return false;
}

// Keep a marked DST usable when an incoming JUMP starts at the driver or its routing Tile.
// Called by backward_dst_deadends_regression().
bool TraceRouteBackward::isDeadend(fpga::Tile &tile, int dst,
                                   fpga::Coord destination,
                                   const BackwardResolveIndex &index)
{
    if (dst < 0 || !tile.cb.dst_deadend.nodes.testBit(dst))
        return false;
    const auto *resource = fpga::Device::current().getTile(destination.x, destination.y);
    return !anyIncomingTile(incomingJumps(index, tile, dst), [&](const fpga::Tile &source)
    {
        return source.coord == destination || (resource && resource->cb_coord == source.coord);
    });
}

// Mark a DST only when at least one predecessor exists and all their eligible DSTs are marked.
// Called by TraceRouteBackward::visitAllFastBackward() and backward_dst_deadends_regression().
bool TraceRouteBackward::markDeadend(fpga::Tile &tile, int dst,
                                     const BackwardResolveIndex &index)
{
    if (dst < 0 || tile.cb.dst_deadend.nodes.testBit(dst))
        return false;

    bool reached = false;
    const bool live = anyIncomingTile(incomingJumps(index, tile, dst), [&](const fpga::Tile &source)
    {
        reached = true;
        source.cb_type->ensureDerivedMasks();
        const NodeMask eligible = source.cb_type->valid_dst_nodes | source.incoming_dst_nodes;
        // Reverse occupancy can also unwind or change after preemption.
        return (eligible & ~source.cb.dst_deadend.nodes) != NodeMask{};
    });

    if (!reached || live)
        return false;
    tile.cb.dst_deadend.nodes.setBit(dst);
    logBackwardDeadend(tile, dst);
    return true;
}

// Log the backward trace Tile, DST and target coordinates.
// Called by TraceRouteBackward::visitAllFastBackward().
void TraceRouteBackward::debug_trace(std::ostream *out, fpga::Tile &tile,
                                     int dst, fpga::Coord source_hint)
{
    if (out)
        *out << "BACKWARD_TRACE tile=(" << tile.coord.x << ',' << tile.coord.y
             << ") dst=" << dst << " aim=(" << source_hint.x << ','
             << source_hint.y << ")\n";
}

// Log the result of probing a candidate Takeoff SRC.
// Called by TraceRouteBackward::visitAllFastBackward().
void TraceRouteBackward::debug_probe(std::ostream *out, fpga::Tile &tile,
                                     int src, bool accepted)
{
    if (out)
        *out << "BACKWARD_TRACE_PROBE tile=(" << tile.coord.x << ','
             << tile.coord.y << ") src=" << src << " accepted=" << accepted
             << '\n';
}

// Report the exact DST where the branch reached the current depth limit.
// Called by TraceRouteBackward::visitAllFastBackward().
void TraceRouteBackward::debug_depth_limit(std::ostream *out, fpga::Tile &tile,
                                           int dst, size_t depth)
{
    if (out)
        *out << "BACKWARD_TRACE_DEPTH_LIMIT tile=(" << tile.coord.x << ','
             << tile.coord.y << ") dst=" << dst << " depth=" << depth << '\n';
}

// Preserve the deepest failed route suffix without affecting search.
// Called by TraceRouteBackward::visitAllFastBackward().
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
// Called by TraceRouteBackward::visitAllFastBackward() and TraceRouteBackward::tryBlockedTakeoff().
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

// Charge only terminal traversal since the preceding reverse search.
void TraceRouteBackward::IngressVisitor::chargeLanding(StepWork &step) const
{
    const size_t used = step.checkpoint - step.remaining;
    result.expansions_used += used;
    if (trace.moving_work_left)
        *trace.moving_work_left -= used;
    step.checkpoint = step.remaining;
}

// Continue from a leased suffix at its actual depth. A resolved endpoint
// already has a depth allowance; a driver resolver may schedule several.
bool TraceRouteBackward::IngressVisitor::visitIngress(
    const BackwardTerminalIngress &ingress, size_t depth, StepWork *step) const
{
    size_t *ingress_work = nullptr;
    if (step)
    {
        chargeLanding(*step);
        if (route_depth && ingress.tile != &step->target)
            ingress_work = &step->by_dst.try_emplace({ingress.tile, ingress.dst},
                                                     nearby_takeoff_limit).first->second;
    }

    const bool joined = endpoint_budget
        ? visitAtDepth(ingress, {
            .budget = endpoint_budget->budget, .work = endpoint_budget->budget.states_left,
            .limit = hop_limit, .root_limit = hop_limit, .cutoff = endpoint_budget->cutoff,
            .landing_depth = depth, .endpoint = &endpoint_budget->endpoint})
        : visitScheduledIngress(ingress, depth, ingress_work);

    if (step)
    {
        step->limit_reached |= result.expansion_limit_reached;
        if (trace.moving_work_left)
            step->remaining = std::min(step->remaining, *trace.moving_work_left);
        step->checkpoint = step->remaining;
    }
    return joined;
}

// A relay consumes STEP depth but is not a recursive JUMP. Both limits
// include the Landing, regardless of where the retained prefix ends.
bool TraceRouteBackward::IngressVisitor::visitAtDepth(
    const BackwardTerminalIngress &ingress, const LandingDepth &depth) const
{
    if (depth.landing_depth > depth.limit)
    {
        depth.cutoff = true;
        return false;
    }
    auto *distance_bound = route_depth && !ingress.suffix.empty() &&
        ingress.suffix.back().from != ingress.tile->coord ? route_depth : nullptr;
    const BackwardPass pass{
        .index = index, .result = result, .ingress = ingress, .root_budget = &depth.budget,
        .depth_limit = depth.limit, .root_hop_limit = depth.root_limit, .cutoff = depth.cutoff,
        .decisions = decisions, .takeoff_work_left = takeoff_work_left,
        .nearby_takeoff_limit = nearby_takeoff_limit, .path_states = path_states,
        .route_depth = distance_bound, .endpoint = depth.endpoint, .landing_depth = depth.landing_depth};
    const BackwardStep root{
        .source_hint = source_hint, .stopped = stopped, .remaining_expansions = depth.work,
        .depth = depth.landing_depth, .entering_tile = depth.entering_tile,
        .retained_bounds = depth.retained_bounds, .placement_bounds = depth.placement_bounds,
        .leases = ingress.trace_leases};
    trace.reverse_edges.clear();
    return trace.visitAllFastBackward(BackwardRoute{pass, *ingress.tile, ingress.dst, root});
}

// Trace a Landing through nearby depths and report unfinished STEP work to the enclosing search.
// Called while the terminal walk holds the ingress and supplies its depth.
bool TraceRouteBackward::IngressVisitor::visitScheduledIngress(
    const BackwardTerminalIngress &ingress, size_t landing_depth, size_t *shared_ingress_work) const
{
    auto *moving_work = trace.moving_work_left;
    if (moving_work && *moving_work == 0)
    {
        stopped = result.expansion_limit_reached = true;
        return true;
    }
    const size_t root_limit = moving_work
        ? std::min(trace.max_expansions, *moving_work) : trace.max_expansions;
    const size_t ingress_limit = shared_ingress_work ? std::min(root_limit, *shared_ingress_work) : root_limit;
    if (shared_ingress_work && ingress_limit == 0)
    {
        route_depth->cutoff = true;
        return false;
    }
    RouteSearchBudget budget{"fastSearchBackward", ingress_limit};
    auto &remaining_expansions = budget.states_left;
    result.expansion_limit_reached = false;
    bool cutoff = false;
    const auto destination = trace.fixed_driver_position.value_or(source_hint);
    const size_t step = fastSearchStep(ingress.tile->coord, destination);
    // A fixed driver uses the root STEP including its external Landing.
    // An open placement still has the ingress limit measured toward the old driver.
    const size_t ingress_hop_limit = route_depth && trace.fixed_driver_position
        ? hop_limit : std::min(hop_limit, 10 * step);
    const size_t depth_limit = route_depth ? std::min(ingress_hop_limit, route_depth->limit) : ingress_hop_limit;
    const auto &device = fpga::Device::current();
    const bool scan_placements = trace.engine == RouteSearchEngine::moving_trunk &&
        trace.docking->placement_allowed && !trace.retained_anchors &&
        trace.fixed_driver_tiles.empty() && !trace.fixed_driver_position;
    RoutePlacementBounds all_placements{{0, 0}, {device.size_width - 1, device.size_height - 1}};
    if (scan_placements && trace.overshoot.held_sink)
    {
        const auto sink = *trace.overshoot.held_sink;
        const int margin = held_route_overshoot_tiles;
        all_placements.minimum.x = std::max(0, std::min(source_hint.x, sink.x) - margin);
        all_placements.minimum.y = std::max(0, std::min(source_hint.y, sink.y) - margin);
        all_placements.maximum.x = std::min(device.size_width - 1, std::max(source_hint.x, sink.x) + margin);
        all_placements.maximum.y = std::min(device.size_height - 1, std::max(source_hint.y, sink.y) + margin);
        // Each JUMP narrows these possible driver sites. A relay may leave this rectangle
        // if its complete path can still fit the corridor of an eligible new driver.
    }
    RetainedBounds retained_bounds{source_hint, source_hint};
    if (trace.retained_anchors)
        for (const auto &[anchor, route] : *trace.retained_anchors)
        {
            const auto origin = anchor.first->coord;
            retained_bounds.lowest.x = std::min(retained_bounds.lowest.x, origin.x);
            retained_bounds.lowest.y = std::min(retained_bounds.lowest.y, origin.y);
            retained_bounds.highest.x = std::max(retained_bounds.highest.x, origin.x);
            retained_bounds.highest.y = std::max(retained_bounds.highest.y, origin.y);
        }
    // Keep the root depth available to a Takeoff that reaches this pass's shorter STEP limit.
    // Called by IngressVisitor::visitScheduledIngress() for shallow passes and deeper Landing and placement traces.
    const auto trace_ingress = [&](size_t hops, size_t &work_remaining, bool &pass_cutoff)
    {
        // An open driver trace still needs a JUMP from its SRC to this DST.
        // A retained branch may end at the DST itself.
        const bool open_takeoff = !trace.fixed_driver_position && trace.fixed_driver_tiles.empty() &&
            !trace.retained_anchors;
        if (open_takeoff && landing_depth == hops)
        {
            pass_cutoff = true;
            return false;
        }
        return visitAtDepth(ingress, {
            .budget = route_depth ? *route_depth->budget : budget, .work = work_remaining,
            .limit = hops, .root_limit = ingress_hop_limit, .cutoff = pass_cutoff,
            .landing_depth = landing_depth, .entering_tile = RouteTileVisit::visits(*ingress.tile) == 0,
            .retained_bounds = trace.retained_anchors ? &retained_bounds : nullptr,
            .placement_bounds = scan_placements ? &all_placements : nullptr});
    };
    const size_t initial_depth = trace.docking->initial_moving_depth;
    bool joined = false;
    if (route_depth)
    {
        joined = trace_ingress(depth_limit, remaining_expansions, cutoff);
        route_depth->cutoff |= !joined && cutoff && depth_limit < ingress_hop_limit;
    }
    else
    {
        // Try other arrivals at the current depth before following a long detour.
        // Search one backward depth with the root timer and remaining states.
        // Called by visitAllFastSearchDepths() for each reached depth boundary.
        const auto try_depth = [&](size_t hops, bool &pass_cutoff)
        {
            return trace_ingress(hops, remaining_expansions, pass_cutoff);
        };
        // Stop reopening the ingress after the root allowance expires.
        // Called by visitAllFastSearchDepths() between all backward passes.
        const auto stop_depths = [&]
        {
            return stopped || RouteSearchBudget::expired(&budget);
        };
        const bool distant_heading = !withinSearchWindow(ingress.tile->coord, destination,
                                                           fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
        if (scan_placements && (prefer_shallow_placement || ingress_limit > route_detail::fixed_trace_budget))
        {
            // The nearest nonlocal driver can be one Tile away. Its first STEP
            // includes a direct departure and a turn toward a held input.
            // A short retry after rejecting a route still uses the heading STEP.
            // Only the deeper placement scan has work for intermediate depths.
            const bool resume_nearby = trace.max_expansions > route_detail::full_search_states_per_hop &&
                !prefer_shallow_placement && initial_depth > 1 && initial_depth < step;
            joined = route_detail::visitAllPlacementDepths(ingress.tile->coord, destination, depth_limit,
                try_depth, stop_depths, resume_nearby ? 0 : initial_depth,
                resume_nearby ? initial_depth : prefer_shallow_placement ? 1 : 2);
        }
        else
        {
            // A retained tree can have an earlier branch than its source hint.
            // Reserve at least half the states for tracing to the hint itself.
            const size_t probe_budget = std::min(route_detail::fixed_trace_budget, ingress_limit / 2);
            // Two retained DSTs can be one JUMP apart even when their Tiles
            // are far apart. Check that depth before spending a full STEP.
            const bool fork = ingress.pin < 0 && ingress.suffix.empty();
            const size_t branch_depth = fork ? 1 :
                fastSearchStep({0, 0}, {fpga::ROUTE_DIRECTION_SWITCH_DISTANCE, 0});
            if (trace.retained_anchors && !initial_depth && probe_budget && (fork || distant_heading) &&
                depth_limit > branch_depth)
            {
                size_t left = probe_budget;
                joined = trace_ingress(branch_depth, left, cutoff);
                remaining_expansions -= probe_budget - left;
                if (result.expansion_limit_reached && !trace.docking->searchStopped())
                {
                    result.expansion_limit_reached = false;
                    stopped = false;
                    joined = false;
                }
            }
            if (!joined)
                joined = visitAllFastSearchDepths(ingress.tile->coord, destination, depth_limit,
                                             try_depth, stop_depths, initial_depth);
        }
    }
    const size_t used = ingress_limit - remaining_expansions;
    result.expansions_used += used;
    if (moving_work)
        *moving_work -= used;
    if (shared_ingress_work)
        *shared_ingress_work -= used;
    if (joined && result.success && trace.docking->commit_reached_driver)
    {
        // The fold already finished the route. Only the enclosing connection deadline still applies.
        RouteSearchBudget::expired(nullptr);
        return true;
    }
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
    stopped = (moving_work && *moving_work == 0) || trace.docking->searchStopped();
    return stopped;
}

// Share one root work allowance across Landing and Takeoff at each requested backward depth.
// Called by visitBackwardTraceToTakeoff(), visitMovingConnection(), visitFixedConnection(), and the Backward engine fixtures.
BackwardTakeoffRoute TraceRouteBackward::visitBackward(fpga::Tile &target, NodeMask pins,
                                             fpga::Coord source_hint,
                                             BackwardResolveIndex &index,
                                             std::ostream *decisions,
                                             const BackwardTerminalIngress *landing,
                                             const NodeMask &reserved_terminal_joints,
                                             size_t *takeoff_work_left, size_t hop_limit,
                                             size_t nearby_takeoff_limit, bool prefer_shallow_placement)
{
    BackwardTakeoffRoute result;
    bool stopped = false;
    result.failure_tile = &target;
    if (!target.cb_type || !docking || (!retained_anchors &&
        !docking->hasDriver() && !docking->blocked_driver_probe && fixed_driver_tiles.empty()))
        return result;
    RouteEndpoints::prepareBackwardTrace(index);
    // Preserve the heading order during the one-hop work probe. In the full
    // placement scan, deepen all external Landings together so a long LOCAL
    // chain cannot select a distant Takeoff ahead of a shallow placement.
    const bool shallow_placement = prefer_shallow_placement && fixed_driver_tiles.empty() &&
        engine == RouteSearchEngine::moving_trunk && docking->placement_allowed &&
        max_expansions > route_detail::full_search_states_per_hop;
    const bool search_by_length = (fixed_driver_position || shallow_placement) && !landing && !retained_anchors &&
        hasExternalLanding(*docking, target, pins, reserved_terminal_joints, index);
    const auto *caller_accept = accept_route;
    auto *caller_work = moving_work_left;
    const size_t initial_work = caller_work ? std::min(*caller_work, max_expansions) : max_expansions;
    const size_t step = fixed_driver_position ? fastSearchStep(target.coord, *fixed_driver_position) : 1;
    RouteSearchBudget depth_budget{fixed_driver_position ? "fastSearchBackwardFixedDriver" :
                                    "fastSearchBackwardPlacement", initial_work};
    auto &depth_work = depth_budget.states_left;
    absl::flat_hash_map<std::pair<const fpga::Tile *, int>, size_t> step_ingress_work;
    absl::flat_hash_map<const fpga::Tile *, size_t> tile_distances;
    std::deque<std::pair<const fpga::Tile *, size_t>> pending_tiles;
    size_t distance_work = std::min(initial_work, nearby_takeoff_limit);
    if (search_by_length && index.device)
        for (const auto &driver : fixed_driver_tiles)
            if (driver.tile && tile_distances.try_emplace(driver.tile, 0).second)
                pending_tiles.emplace_back(driver.tile, 0);
    // Rule out a JUMP search when even the relaxed Tile graph needs more hops.
    // Called by visitAllFastBackward() for the last arrival and its possible predecessor Tiles.
    // Expanding successive Tile layers gives a lower bound regardless of which nodes a route leases.
    const auto within_driver_hops = [&](const fpga::Tile &tile, size_t hops)
    {
        if (!index.device || fixed_driver_tiles.empty() || tile_distances.empty())
            return true;
        while (!pending_tiles.empty() && pending_tiles.front().second < hops)
        {
            if (const auto known = tile_distances.find(&tile); known != tile_distances.end())
                return known->second <= hops;
            if (!distance_work)
                return true;
            RouteSearchBudget::expired(&depth_budget);
            --distance_work;
            const auto [departure, previous_hops] = pending_tiles.front();
            pending_tiles.pop_front();
            // Count each Tile once regardless of its current occupancy.
            // Called by visitAllForwardTileNeighbors() for each neighbor of the preceding layer.
            visitAllForwardTileNeighbors(*index.device, *departure, [&](const fpga::Tile *arrival)
            {
                const size_t distance = previous_hops + 1;
                if (arrival && tile_distances.try_emplace(arrival, distance).second)
                    pending_tiles.emplace_back(arrival, distance);
            });
        }
        const auto known = tile_distances.find(&tile);
        return known != tile_distances.end() && known->second <= hops;
    };
    // Bypass a repeated external Landing path before leasing it if this STEP spent the DST's allowance.
    // Called by RouteEndpoints::TerminalSearch::visitTerminalIngress().
    const auto ingress_has_work = [&](const fpga::Tile &tile, int dst)
    {
        const auto work = step_ingress_work.find({&tile, dst});
        return work == step_ingress_work.end() || work->second != 0;
    };
    BackwardRouteDepth depth{.limit = step, .budget = &depth_budget,
                            .ingress_has_work = ingress_has_work,
                            .within_driver_hops = within_driver_hops};
    // Check the complete Takeoff, transit and Landing length at the current STEP.
    // Called when the physical trace or its forward Takeoff join has a complete route.
    const TakeoffPathAccept accept_at_depth = [&](std::span<const fpga::Wire> route)
    {
        if (route_detail::routeSearchDepth(route) > depth.limit)
        {
            depth.cutoff = true;
            return false;
        }
        return !caller_accept || (*caller_accept)(route);
    };
    // Restore the caller's accept callback and charge all completed STEP passes to its work allowance.
    // Called when visitBackward() returns or unwinds after a timeout.
    const on_return restore_search([&]
    {
        if (search_by_length && caller_work)
            *caller_work -= initial_work - depth_work;
        moving_work_left = caller_work;
        accept_route = caller_accept;
    });
    if (search_by_length)
    {
        moving_work_left = &depth_work;
        accept_route = &accept_at_depth;
        RouteSearchBudget::enterSearch(&depth_budget);
    }
    size_t landing_expansions = moving_work_left
        ? std::min(max_expansions, *moving_work_left) : max_expansions;
    BackwardTakeoffStateView candidate_path_states;
    auto *path_states = accept_retained_candidate ? &candidate_path_states : nullptr;
    const IngressVisitor visit_ingress{*this, source_hint, index, decisions, result, stopped,
        takeoff_work_left, hop_limit, nearby_takeoff_limit, path_states, prefer_shallow_placement,
        search_by_length ? &depth : nullptr};
    bool ingress_limit_reached = false;
    auto landing_bounds = overshoot;
    landing_bounds.held_sink.reset();
    do
    {
        const size_t before = landing_expansions;
        depth.cutoff = false;
        step_ingress_work.clear();
        if (decisions && search_by_length)
            *decisions << "BACKWARD_ROUTE_STEP depth=" << depth.limit << '\n';
        IngressVisitor::StepWork work{target, landing_expansions, step_ingress_work,
                                      ingress_limit_reached};
        const landing_detail::LandingIngressWalk walk{
            *docking, result, stopped, landing_expansions, decisions,
            overshoot.bound_local_landing ? &landing_bounds : nullptr, fixed_driver_position,
            search_by_length ? &depth : nullptr, landing, retained_anchors != nullptr, path_states};
        visit_ingress.visitLanding(
            {{target, pins, reserved_terminal_joints}, source_hint, index}, walk, &work);
        if (!search_by_length)
            break;
        landing_expansions = std::min(max_expansions, depth_work);
        if (result.success || stopped || !depth.cutoff || !depth_work ||
            docking->searchStopped() || RouteSearchBudget::expired(&depth_budget) || before == 0)
            break;
        if (depth.limit >= hop_limit)
            break;
        depth.first_pass = false;
        // Once the external Landing bounds are available, try every feasible
        // depth. A full STEP increment can hide a shorter Takeoff to the same DST.
        if (depth.minimum_depth.empty())
            depth.limit += step;
        else
        {
            size_t minimum = std::numeric_limits<size_t>::max();
            // Each mapped input may have a different lower bound.
            // Called once per pin before deepening the backward search.
            visitAllSearchNodes(*target.cb_type, fpga::CB_NODE_LOCAL, pins, [&](int pin)
            {
                const auto bound = depth.minimum_depth.find({&target, fpga::CB_NODE_LOCAL, pin});
                minimum = std::min(minimum, bound == depth.minimum_depth.end() ? 0 : bound->second);
                return minimum == 0;
            });
            ++depth.limit;
            if (minimum != std::numeric_limits<size_t>::max())
                depth.limit = std::max(depth.limit, minimum);
        }
        depth.limit = std::min(depth.limit, hop_limit);
    }
    while (landing_expansions != 0);
    if (!result.success)
        result.expansion_limit_reached |= ingress_limit_reached ||
            (moving_work_left && *moving_work_left == 0);
    return result;
}

// Trace back from a sink while preserving the JOINTs reserved for other packed inputs.
// Called by RouteDesign::driverMoving(), with calls in 1.1_start_from_local_also_preemption.cpp,
// 1.2_trace_backward.cpp, 1.4_trace_docking_5x5.cpp, 4.1_fixed_driver_takeoff.cpp, backwards_resolve.cpp,
// fanout_gap_replay.cpp, source_boundary_restarts.cpp and source_local_output.cpp.
// Start the backward trace with the caller's Takeoff allowance, hop limit and placement depth order.
// Called by RouteDesign::driverMoving() and direct backward routing tests, including 8.35 and 8.78.
BackwardTakeoffRoute visitBackwardTraceToTakeoff(
    fpga::Tile &target, NodeMask pins, fpga::Coord source_hint,
    BackwardResolveIndex &index, const BackwardTakeoffProbe &probe,
    const BackwardTakeoffCancel &cancel,
    const BackwardTakeoffStateView *state_view, std::ostream *decisions,
    size_t max_expansions, const RouteEndpoints::PlacementAllowed &placement_allowed,
    RouteSearchEngine engine, BackwardBlockedTakeoffProbe blocked_driver_probe,
    std::span<const FixedDriverTakeoff> fixed_driver_tiles,
    FixedTakeoffPreemptionProbe fixed_takeoff_preemption,
    const BackwardTerminalIngress *landing,
    const NodeMask &reserved_terminal_joints,
    size_t *takeoff_work_left, const TakeoffPathAccept &accept_route, size_t *moving_work_left,
    std::optional<fpga::Coord> fixed_driver_position, RouteOvershoot overshoot,
    size_t nearby_takeoff_limit, size_t hop_limit, bool prefer_shallow_placement,
    size_t initial_moving_depth, const TraceRouteBackward::ReachedDriver *try_reached_driver,
    bool fixed_driver_retrace)
{
    RouteEndpoints docking;
    docking.placement_allowed = placement_allowed;
    docking.driver_probe = &probe;
    docking.blocked_driver_probe = std::move(blocked_driver_probe);
    docking.fixed_takeoff_preemption = std::move(fixed_takeoff_preemption);
    docking.search_cancel = &cancel;
    docking.driver_state = state_view;
    docking.initial_moving_depth = initial_moving_depth;
    docking.commit_reached_driver = try_reached_driver != nullptr;
    TraceRouteBackward trace;
    trace.docking = &docking;
    trace.fixed_driver_tiles = fixed_driver_tiles;
    trace.fixed_driver_position = fixed_driver_position;
    trace.fixed_driver_retrace = fixed_driver_retrace;
    trace.overshoot = overshoot;
    trace.accept_route = accept_route ? &accept_route : nullptr;
    trace.try_reached_driver = try_reached_driver;
    trace.moving_work_left = moving_work_left;
    trace.engine = engine;
    trace.max_expansions = max_expansions;
    return trace.visitBackward(target, pins, source_hint, index, decisions, landing,
                     reserved_terminal_joints, takeoff_work_left, hop_limit,
                     nearby_takeoff_limit, prefer_shallow_placement);
}

} // namespace pnr
