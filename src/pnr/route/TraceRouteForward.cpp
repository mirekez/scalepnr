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
namespace
{
using route_detail::ROUTE_POS_SOURCE;
using route_detail::ROUTE_POS_TRANSIT;
using route_detail::ROUTE_POS_FORK;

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
// Check whether a marked JUMP can Ground at a mapped or placeable endpoint.
// Called by TraceRouteForward::canFinishJump() and TraceRouteForward::traceForwardPath().

} // namespace

// Check a learned dead end while allowing a jump that reaches the destination Tile.
// Called by RouteDesign::repairTaskGapsImpl(), RouteDesign::routeOutTry(),
// RouteRepair::RepairSuccessorSearch::sourceAvailable(),
// RouteRepair::RepairSuccessorSearch::visitOrderedSuccessors(),
// RouteRepair::repairFromSource() and extendTree(), with calls in fanout_gap_replay.cpp.
// Each physical anchor can have a different Tile and dead-end state.
//
// A terminal anchor does not need another SRC and may bypass a learned mark.
bool TraceRouteForward::isDeadend(fpga::Tile &tile, int src,
                                  fpga::Coord destination)
{
    if (src < 0 || !tile.cb.src_deadend.nodes.testBit(src))
        return false;
    return !visitForwardJumpTargets(fpga::Device::current(), tile, src, [&](const fpga::TileJumpTarget &target)
    {
        return target.tile && isDestinationRouteTile(*target.tile, destination);
    }, [] { return false; });
}
// Preserve marked departures that reach the requested Tile directly.
// Called by the forward trace regressions.

// Keep a marked JUMP if any resolved anchor can finish the connection.
// Called by TraceRouteForward::traceForwardPath().
// Each physical anchor can lead to a different Crossbar and packing result.
bool TraceRouteForward::canFinishJump(fpga::Tile &tile, int src,
                                      fpga::Coord aim, RouteSearchBudget *placement_budget) const
{
    return visitForwardJumpTargets(fpga::Device::current(), tile, src, [&](const fpga::TileJumpTarget &target)
    {
        return target.tile && canGroundMarkedAnchor(*docking, *target.tile, aim, placement_budget);
    }, [] { return false; });
}
// Check all destinations before skipping a marked SRC.
// Called by TraceRouteForward::traceForwardPath().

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
bool TraceRouteForward::markDeadend(fpga::Tile &tile, int src)
{
    if (src < 0 || tile.cb.src_deadend.nodes.testBit(src))
        return false;
    bool reached = false;
    const bool live = visitForwardJumpTargets(fpga::Device::current(), tile, src, [&](const fpga::TileJumpTarget &target)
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
// Propagate a dead end only when every resolved exit is exhausted.
// Called by recordDeadend() and the forward trace regressions.

// Failure replay can read the marks that were visible to the original walk.
// Called by TraceRouteForward::traceForwardPath().
bool TraceRouteForward::markedForTransit(fpga::Tile &tile, int src) const
{
    if (!tile.cb.src_deadend.nodes.testBit(src))
        return false;
    const auto *replay = diagnostic ? diagnostic->deadend_replay : nullptr;
    return !replay || !replay->replaying ||
           !replay->learned.contains({&tile, fpga::CB_NODE_SRC, src});
}

// Report a newly learned mark without deriving it from failed placement probes.
// Called by TraceRouteForward::traceForwardPath().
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
// Called by TraceRouteForward::traceForwardPath().
void TraceRouteForward::rememberExhaustion(fpga::Coord coord,
                                           fpga::CBNodeNameType type,
                                           int node, size_t depth)
{
    if (!budget_exhausted && depth > exhausted_hop.depth)
        exhausted_hop = {coord, type, node, depth};
}

struct TraceRouteForward::ForwardPruning
{
    JumpDistance distance;
    int final_src;

    bool canFinish(const fpga::Tile &tile, int dst, size_t remaining, bool first_jump) const
    {
        const size_t last_jump = final_src >= 0 ? 1 : 0;
        if (remaining < last_jump || distance.minDistance(tile.coord) > remaining - last_jump)
            return false;
        if (final_src < 0)
            return true;
        if (remaining == 1)
            return tile.cb_type && tile.cb_type->dst_src.get(dst).nodes.testBit(final_src);
        // Screen decoy first arrivals in the three-JUMP pass. Deeper branches
        // keep their existing work distribution and angle order.
        if (first_jump && remaining == 2 && tile.coord != distance.sink)
        {
            const auto neighbors = fpga::Device::current().routingTileNeighbors(tile);
            if (neighbors)
                return std::ranges::find(neighbors->jumps, distance.sink, &fpga::Tile::coord) !=
                    neighbors->jumps.end();
        }
        return true;
    }
    // Bound the remaining JUMPs and check connectivity to a unique final SRC within this STEP.
    // Called by TraceRouteForward::traceForwardPath() before descending into a transit DST.
    // Physical JUMP neighbors are Tile pointers with coordinates outside the Crossbar masks.

    // A failed depth is valid only for the current fixed target and occupancy.
    absl::flat_hash_map<BackwardResolveKey, size_t, BackwardResolveKeyHash> failed;
    size_t path_dependencies = 0;
};

struct TraceRouteForward::FirstJumpWork
{
    struct Anchor
    {
        size_t expanded = 0;
        size_t landing_left;
    };

    size_t limit;
    TakeoffLandingBudget *landing;
    absl::flat_hash_map<std::tuple<int, const fpga::Tile *, int>, Anchor> spent;
    bool share_arrival_work = false;
    size_t limited_depth = 0;
};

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
    size_t queued = 0;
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
    const auto trace_root = [&](size_t depth_limit, bool &reached_limit, size_t expansion_end = 0)
    {
        return traceForwardPath(forward_origin ? *forward_origin : tile->coord,
                    aim, depth_target, queued, reentries, *tile, node, type, -1, 1,
                    share_arrival_visit ? 2 : 1, &budget, depth_limit,
                    expansion_end ? expansion_end : max_expansions,
                    reached_limit, false, first_jumps.limit ? &first_jumps : nullptr,
                    placement_bounds, pruning ? &*pruning : nullptr);
    };
    // Start a forward pass with the same root budget and active arrival.
    // Called at each hop limit for a Takeoff join, placement scan or fixed target searched forward.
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
        const auto trace_deeper = [&](size_t hops, bool &reached_limit)
        {
            if (short_takeoff && hops <= short_takeoff_hops)
            {
                reached_limit = true;
                return false;
            }
            const bool found = trace_root(hops, reached_limit);
            if (hop_cutoff && hops == max_hops)
                *hop_cutoff |= reached_limit;
            return found;
        };
        // Reuse the completed two-JUMP check and run each broader depth once.
        // Called by iterativeFastSearch() for Forward, placement and exact Takeoff passes.
        const auto stop_depths = [&]
        {
            return cancelled || RouteSearchBudget::expired(&budget) || (projection && projection->stopped());
        };
        // Keep one timer across all STEP passes for this start.
        // Called by both placement and fixed endpoint searches in run().
        const bool check_nearby_placements = placement_bounds && engine == RouteSearchEngine::moving_destination &&
            max_expansions > route_detail::initial_moving_placement_states &&
            !withinSearchWindow(tile->coord, depth_target, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
        const auto trace_steps = [&](size_t depth)
        {
            if (check_nearby_placements)
                route_detail::searchPlacementByStep(tile->coord, depth_target, limit, trace_deeper, stop_depths,
                    depth >= hop_step ? depth : 0, std::max(size_t{1}, depth));
            else
                iterativeFastSearch(tile->coord, depth_target, limit, trace_deeper, stop_depths, depth);
        };
        // Start or resume STEP while preserving the nearby depths available to Moving.
        // Called for the bounded first-JUMP pass and its continuation within this root.
        trace_steps(0);
        if (extend_first_jump_work && first_jumps.limited_depth && !success &&
            budget.states_left && !stop_depths())
        {
            if (diagnostic && diagnostic->decisions)
                *diagnostic->decisions << "FORWARD_TAKEOFF_EXTEND depth=" << first_jumps.limited_depth
                    << " consumed=" << max_expansions - budget.states_left << " limit=" << max_expansions << '\n';
            first_jumps.limit = 0;
            trace_steps(first_jumps.limited_depth);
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
        diagnostic->finish_anchor(queued, *this);
    return success;
}
// Share the forward deadline and state allowance across short Takeoffs, STEP passes and placement continuations.
// Called by searchReplacementPath(), searchFreeTakeoffAnchor(), routeForwardToPlacement(), traceFixedConnection(), traceMovingConnection() and Forward replay tests.


bool TraceRouteForward::traceForwardPath(fpga::Coord start, fpga::Coord aim, fpga::Coord destination,
                                         size_t &queued, ReentryCounts &reentries, fpga::Tile &tile, int arrival,
                                         fpga::CBNodeNameType type, long long parent,
                                         size_t depth, size_t same_tile_depth,
                                         RouteSearchBudget *net_budget, size_t depth_limit, size_t expansion_end,
                                         bool &cutoff, bool terminal_only, FirstJumpWork *first_jump_work,
                                         const RoutePlacementBounds *placement_bounds,
                                         ForwardPruning *pruning, bool share_direct_work,
                                         const TracePathLeases *trace_leases, bool *landing_depends_on_departure,
                                         const ArrivalFilter *accept_transit)
{
    if (!routeSearchHasStackRoom() || (projection && projection->stopped()))
        return false;
    const auto used = [&] { return max_expansions - net_budget->states_left; };
    // Compute the current expansion offset from this root's remaining states.
    // Called by traceForwardPath() for the current STEP and branch boundaries.
    if (!RouteSearchBudget::enterExpansion(net_budget, depth == 1, used()))
    {
        cancelled = true;
        return false;
    }
    const bool joins_suffix = join_tile == &tile && type == fpga::CB_NODE_DST && arrival == join_dst;
    auto &state = projection ? projection->state(tile) : tile.cb;
    const auto visits = projection ? state.route_visits : RouteTileVisit::visits(tile);
    auto *visited_tile = same_tile_depth == 1 && (!joins_suffix || visits == 0)
        ? &tile : nullptr;
    std::optional<RouteTileVisit> visit(std::in_place, visited_tile, &state);
    if (!visit->accepted)
    {
        ++tile_visit_rejects;
        return false;
    }
    const auto leave = [&] { visit.reset(); };
    const auto reenter = [&]
    {
        visit.emplace(visited_tile, &state);
        return visit->accepted;
    };
    // Release and restore this Tile visit while the reached sink owns the call stack.
    // Called by TracePathLeases when folding a Forward placement candidate.
    const TracePathLeases visited{trace_leases, leave, reenter};
    trace_leases = docking->commit_reached_sink ? &visited : nullptr;

    // Sample the stage periodically during fast transit.
    if ((depth == 1 || (used() & 255) == 0) && docking->searchStopped())
    {
        cancelled = true;
        return false;
    }
    if (used() >= expansion_end && expansion_end < max_expansions)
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
    const size_t cursor = queued++;
    const bool root = depth == 1;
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
            const auto finish_join = [&]
            {
                const RouteSearchBudget::Pause pause{net_budget};
                return !RouteSearchBudget::expired(net_budget) &&
                    docking->commit_reached_sink(fragments, anchor);
            };
            // Complete a fixed Takeoff with the forward and backward temporary leases suspended.
            // Called at the exact join between the two traces.
            return success = trace_leases->withLiveLeases(finish_join);
        }
        return success = true;
    }
    RouteDiagnostic::PathScope diagnostic_scope{diagnostic, tile, type,
                                                       arrival, cursor};
    if (diagnostic)
    {
        diagnostic->attach_deadline_stream();
        diagnostic->enter(tile, type, arrival, aim, cursor, parent, depth,
                          same_tile_depth, *this);
        diagnostic->state(cursor, parent, tile, type, arrival);
    }

    // RouteEndpoints owns terminal enumeration; this call owns only one Tile hop.
    const bool terminal_within_bounds = !placement_bounds || placement_bounds->contains(tile.coord);
    const size_t before_terminal = fragments.size();
    const bool owned_anchor = before_terminal && fragments.back().owns_anchor;
    // A mapped input cannot Ground directly on a transit Tile. Avoid
    // suspending the search timer for a callback that would return immediately.
    const bool mapped = docking->sink_probe_mode == RouteEndpoints::SinkProbeMode::mapped_landing;
    // Exact Takeoffs finish at joins_suffix above. They have no sink callback to time.
    const bool probe_terminal = !join_tile && terminal_within_bounds &&
        ((!mapped && !projection) || std::ranges::find(docking->terminal_tiles, &tile) != docking->terminal_tiles.end());
    bool lost_arrival = false;
    const auto try_terminal = [&]()
    {
        if (projection)
            return success = projection->finish_local({&tile, type, arrival}, {depth_limit - (depth - 1), &cutoff});
        if (diagnostic &&
            ((type == fpga::CB_NODE_DST && docking->canProbeSink(tile, net_budget)) ||
             (type == fpga::CB_NODE_LOCAL && docking->hasLocalTerminal() &&
              !tile.cb.local_busy.nodes.testBit(arrival))))
            diagnostic->before_probe(type, docking->hasLocalTerminal());
        if (!docking->appendTerminal(tile, type, arrival, fork, terminal_only, fragments, net_budget,
                                     {depth_limit - (depth - 1), &cutoff}) ||
            RouteSearchBudget::expired(net_budget))
            return false;

        const bool arrival_was_leased = RouteEndpoints::terminalMask(state, type).testBit(arrival);
        const auto finish_sink = [&]
        {
            const RouteSearchBudget::Pause pause{net_budget};
            if (RouteSearchBudget::expired(net_budget))
                return false;
            if (diagnostic && diagnostic->decisions)
                *diagnostic->decisions << "FORWARD_FOLD_SINK state=" << cursor << " anchor=" << anchor << '\n';
            return docking->commit_reached_sink(fragments, anchor);
        };
        // Publish the reached placement and complete its connections against live leases.
        // Called by the active lease scopes once a Forward terminal has been reached.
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
    // Offer one packed terminal and undo its fragments on rejection.
    // Called by traceForwardPath() for the first slot and any remaining slots at a dead end.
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
    const bool check_approach = !mapped || probe_terminal ||
        std::ranges::any_of(docking->terminal_tiles, [&](const auto *target)
        {
            return target && withinSearchWindow(tile.coord, target->coord, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
        });
    // Test each mapped sink independently before pausing for reverse Landing.
    // Called by traceForwardPath() on transit Tiles during a placed Forward trace.
    const auto approach = check_approach ? finishApproach(tile, type, arrival, terminal_only, cursor, net_budget)
                                         : RouteEndpoints::ApproachResult::continue_trace;
    if (approach == RouteEndpoints::ApproachResult::connected)
        return true;
    const bool only_mapped_anchor = approach == RouteEndpoints::ApproachResult::failed &&
        engine == RouteSearchEngine::moving_destination && type == fpga::CB_NODE_DST &&
        !docking->terminal_tiles.empty();
    if (approach != RouteEndpoints::ApproachResult::continue_trace && !only_mapped_anchor)
    {
        if (landing_depends_on_departure && approach == RouteEndpoints::ApproachResult::failed)
            *landing_depends_on_departure = true;
        rememberExhaustion(tile.coord, type, arrival, depth);
        budget_exhausted = approach == RouteEndpoints::ApproachResult::anchor_budget_exhausted;
        cancelled = budget_exhausted || approach == RouteEndpoints::ApproachResult::budget_exhausted;
        return false;
    }
    if (cancelled)
        return false;

    if (!docking->canContinueIn(tile))
    {
        rememberExhaustion(tile.coord, type, arrival, depth);
        return false;
    }
    if (type == fpga::CB_NODE_LOCAL &&
        docking->blocksReservedTransit(tile, arrival, root))
        return false;
    if (depth - 1 >= depth_limit)
    {
        // This arrival has already tried its terminal. Deepening cannot help a
        // Tile with no outgoing JUMPs unless a local terminal still needs a turn.
        cutoff |= docking->hasLocalTerminal() || !tile.cb_type->dst_by_src.values.empty();
        rememberExhaustion(tile.coord, type, arrival, depth);
        if (partial_prefix && type == fpga::CB_NODE_DST &&
            !fragments.empty() && fragments.back().from != tile.coord)
        {
            const size_t distance = std::max(std::abs(destination.x - tile.coord.x),
                                             std::abs(destination.y - tile.coord.y));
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
    const bool has_aim = aim.x >= 0 && aim.y >= 0;
    const bool fixed_target = !docking->terminal_tiles.empty();
    const bool check_overshoot = fixed_target &&
        !(root && type == fpga::CB_NODE_LOCAL && depth_limit == 1 && docking->allow_long_takeoff);
    const fpga::Coord angle = has_aim ? aim - tile.coord : fpga::Coord{0, 0};
    RouteSearchBudget::NodeProbeTimer probe_timer;
    const auto stopped = [&]
    {
        return cancelled || (trace_leases && !trace_leases->available) ||
               (expansion_end < max_expansions && used() >= expansion_end) ||
               (projection ? projection->stopped() : probe_timer.expired(net_budget));
    };
    // Open placement already checks the complete local path from the root through searchMappedPin().
    // A terminal accepted outside that callback would skip installation and incident routing.
    const bool probe_local_terminal = !docking->commit_reached_sink && terminal_within_bounds && docking->hasLocalTerminal() &&
        (docking->terminal_tiles.empty() ||
         std::ranges::find(docking->terminal_tiles, &tile) != docking->terminal_tiles.end());
    if (diagnostic)
        diagnostic->busy_exits(cursor, tile, forwardSearchMasks(*tile.cb_type, type, arrival).sources, -1, *this);
    auto *placement_budget = docking->sink_probe_mode == RouteEndpoints::SinkProbeMode::simple ? nullptr : net_budget;
    const bool report_busy = blocked_jump && !root;
    const auto &excluded_sources = report_busy ? empty_mask : state.src_busy.nodes;
    const auto allows_target = [&](const fpga::TileJumpTarget &target, const BackwardResolveKey &key,
                                   size_t available, bool &pass_cutoff)
    {
        if (projection && !projection->allows_arrival(*target.tile, target.dst_node, available,
                                                       pass_cutoff, pruning->failed.size()))
            return false;
        if (target.tile == join_tile && target.dst_node == join_dst)
            return true;
        if (!available || (!projection && !pruning->canFinish(*target.tile, target.dst_node, available - 1, root)))
        {
            pass_cutoff = true;
            return false;
        }
        const auto prior = pruning->failed.find(key);
        if (prior == pruning->failed.end() || prior->second < available - 1)
            return true;
        ++failure_cache_hits;
        pass_cutoff |= prior->second != std::numeric_limits<size_t>::max();
        return false;
    };
    // Use the same destination bounds and failed depths before and after resolving a relay.
    // Called by follow_target() and allow_bridge() when forward pruning is active.
    const auto follow_jump = [&](int src, const CrossbarPath *path, size_t limit, bool &pass_cutoff,
                                 size_t branch_end, bool exact_join_only = false,
                                 bool *check_departure = nullptr)
    {
        const size_t jump_depth = depth + (path ? path->depth : 0);
        const bool marked = !projection && !accept_transit && markedForTransit(tile, src);
        if (marked && !canFinishJump(tile, src, aim, placement_budget))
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
        const auto stop_targets = [&]
        {
            return stopped() || (branch_end != expansion_end && used() >= branch_end) ||
                   (trace_leases && tile.cb.src_busy.nodes.testBit(src));
        };
        // Nested sink routing can claim this SRC before the next target.
        // Called by visitForwardJumpTargets() before resolving each JUMP.
        const auto follow_target = [&](const fpga::TileJumpTarget &target)
        {
            if (projection && projection->work)
                ++projection->work->jump_targets;
            const bool joins_exact = target.tile == join_tile && target.dst_node == join_dst;
            // The first direct pass already offered exact targets. Keep other
            // destinations of the same SRC available in the ordinary pass.
            if (!projection && !accept_transit && root && join_tile && !path && type != fpga::CB_NODE_SRC && joins_exact != exact_join_only)
                return false;
            if ((terminal_only && target.tile != &tile) ||
                (check_overshoot && overshoot.rejects(start, tile.coord, target.tile->coord, destination) &&
                 !(allow_interior_return && !jumpOvershootsTarget(start, tile.coord, destination, 0) &&
                   !jumpOvershootsTarget(start, target.tile->coord, destination, 0))) ||
                (marked && !canGroundMarkedAnchor(*docking, *target.tile, aim, placement_budget)))
                return false;
            if (report_busy && tile.cb.src_busy.nodes.testBit(src))
            {
                if (target.tile->cb.dst_busy.nodes.testBit(target.dst_node))
                    (*blocked_jump)(tile, src, *target.tile, target.dst_node);
                return false;
            }
            const size_t remaining = limit - jump_depth;
            const BackwardResolveKey key{target.tile->coord.x, target.tile->coord.y, target.dst_node};
            if (pruning && !allows_target(target, key, remaining + 1, pass_cutoff))
                return false;
            if (needs_mapped_anchor && std::ranges::find(docking->terminal_tiles, target.tile) ==
                docking->terminal_tiles.end())
            {
                pass_cutoff |= !only_mapped_anchor;
                return false;
            }
            RoutePlacementBounds anchor_bounds;
            if (placement_bounds)
            {
                anchor_bounds = *placement_bounds;
                if (!anchor_bounds.narrow(start, tile.coord, target.tile->coord))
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
                ++reentries[target.tile];
            // A refused exact join still depends on its path after removing internal revisits.
            if (pruning)
                pruning->path_dependencies += size_t(revisiting) + size_t(joins_exact);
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
            if (accept_transit)
            {
                const auto action = (*accept_transit)(*target.tile, target.dst_node, jump_depth);
                if (action != SearchStep::expand)
                    return action == SearchStep::done;
            }
            if (join_tile && jump_depth == limit && !joins_exact)
            {
                // Only the exact DST can finish this pass. Keep the exit eligible at a larger depth.
                pass_cutoff = true;
                return false;
            }

            auto *landing = first_jump_work ? first_jump_work->landing : nullptr;
            auto *anchor_work = first_jump_work
                ? &first_jump_work->spent.try_emplace({src, target.tile, target.dst_node},
                    FirstJumpWork::Anchor{0, landing ? landing->per_anchor : 0}).first->second
                : nullptr;
            if (anchor_work && anchor_work->expanded >= first_jump_work->limit)
                return false;

            const size_t path_begin = fragments.size();
            LeaseScope leases{tile, diagnostic, *this};
            leases.lease(state.src_busy.nodes, src);
            if ((projection && type != fpga::CB_NODE_SRC) || !root || type == fpga::CB_NODE_DST)
                leases.lease(RouteEndpoints::terminalMask(state, type), arrival);
            if (type == fpga::CB_NODE_SRC)
                appendRouteEdge(fragments, tile.coord, type, arrival, target.tile->coord,
                           fpga::CB_NODE_DST, target.dst_node);
            else if (typed_path || type == fpga::CB_NODE_JOINT)
            {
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
                // Record the stack path in driver-to-sink order.
                // Called for typed Crossbar routes and recursively for every preceding bridge.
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
                    ++pruning->path_dependencies;
                    return false;
                }
            }
            if (diagnostic)
            {
                diagnostic->descend(cursor, queued);
                diagnostic->jump(aim, tile, *target.tile, cursor, src, 0, depth);
            }

            const size_t jump_start = used();
            const size_t jump_end = anchor_work
                ? jump_start + std::min(first_jump_work->limit - anchor_work->expanded,
                                        branch_end - jump_start)
                : branch_end;
            const auto dependencies = pruning ? pruning->path_dependencies : 0;
            const auto returns_here = [&]() -> size_t
            {
                const auto it = reentries.find(target.tile);
                return it == reentries.end() ? 0 : it->second;
            };
            // Count returns to this arrival while its descendants are on the stack.
            // Called by follow_jump() around a fixed Takeoff continuation.
            const size_t prior_returns = pruning && !revisiting ? returns_here() : 0;
            bool jump_cutoff = false;
            const size_t before_target = queued;
            // Alternative JOINT chains to the same anchor use the same Landing allowance.
            if (landing)
                landing->remaining = &anchor_work->landing_left;
            const auto advance = [&](const TracePathLeases *active_leases)
            {
                if (root && accept_first_jump && !(*accept_first_jump)(fragments))
                {
                    return false;
                }
                return traceForwardPath(start, aim, destination, queued, reentries, *target.tile, target.dst_node,
                            fpga::CB_NODE_DST, cursor, jump_depth + 1,
                            target.tile == &tile ? same_tile_depth + 1 : 1,
                            net_budget, limit, jump_end, jump_cutoff,
                            terminal_only || marked || only_mapped_anchor,
                            nullptr, placement_bounds ? &anchor_bounds : nullptr, pruning,
                            first_jump_work && first_jump_work->share_arrival_work,
                            active_leases, check_departure, accept_transit);
            };
            // Check an occupied Takeoff continuation before testing any placements beyond it.
            // Called for direct and bridged JUMPs by follow_bridge() and withTransitLeases().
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
            // Hold each typed bridge lease in its own recursive scope.
            // Called below for a Moving departure and recursively for the remaining bridges.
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
            if (pruning && !revisiting && dependencies != pruning->path_dependencies)
                pruning->path_dependencies -= returns_here() - prior_returns;
            // Never reuse a refusal by a path callback or a search affected by earlier leases.
            if (pruning && !joins_exact && !revisiting && !marked && !cancelled &&
                queued != before_target && used() < jump_end &&
                dependencies == pruning->path_dependencies)
                pruning->failed[key] = jump_cutoff ? remaining : std::numeric_limits<size_t>::max();
            // A JUMP that spent its state allowance cannot justify increasing depth.
            const bool jump_exhausted = anchor_work && anchor_work->expanded >= first_jump_work->limit;
            pass_cutoff |= jump_cutoff && !jump_exhausted;
            if (jump_exhausted && extend_first_jump_work && !first_jump_work->limited_depth)
                first_jump_work->limited_depth = limit;
            if (jump_exhausted && diagnostic && diagnostic->decisions)
                *diagnostic->decisions << "FORWARD_TAKEOFF_LIMIT tile=(" << target.tile->coord.x
                    << ',' << target.tile->coord.y << ") dst=" << target.dst_node
                    << " limit=" << first_jump_work->limit << '\n';
            fragments.resize(path_begin);
            return false;
        };
        // Enter the next Tile with the current branch and Crossbar path leased.
        // Called by visitForwardJumpTargets() for each physical target.
        if (visitForwardJumpTargets(fpga::Device::current(), tile, src, follow_target, stop_targets))
            return true;
        pass_cutoff |= branch_end < expansion_end && used() == branch_end;
        if (!projection && !accept_transit && !stopped() && !exact_join_only)
            recordDeadend(tile, src, depth, cursor);
        return stopped();
    };
    // Try each resolved destination once within this depth pass.
    // Called by the SRC, ordered direct, and bridged phases of traceForwardPath().

    const auto depart = [&](int src, const CrossbarPath *path, bool exact, bool more_direct)
    {
        size_t branch_end = expansion_end;
        if (share_direct_work && more_direct)
        {
            const size_t remaining = expansion_end - used();
            branch_end = used() + std::min(remaining, std::max(remaining / 2, depth_limit - depth + 1));
        }
        bool depends_on_path = false;
        if (follow_jump(src, path, depth_limit, cutoff, branch_end, exact, path ? &depends_on_path : nullptr))
            return DepartureResult::accepted;
        return depends_on_path && engine == RouteSearchEngine::trace_forward
            ? DepartureResult::change_path : DepartureResult::rejected;
    };
    // Keep branch accounting and recursive leases in the current trace frame.
    // Called by searchForwardCrossbar() for direct and bridged departures.
    const auto terminal = [&](int local)
    {
        return tryLocalTerminal(tile, type, arrival, local, terminal_only, cursor, net_budget,
                                {depth_limit - depth, &cutoff});
    };
    // Test a reached LOCAL within the same STEP.
    // Called by searchForwardCrossbar() when a local terminal is eligible.
    std::optional<absl::FunctionRef<bool(int)>> visit_terminal;
    if (probe_local_terminal)
        visit_terminal.emplace(terminal);
    const auto allow_bridge = [&](int src)
    {
        const auto usable = [&](const fpga::TileJumpTarget &target)
        {
            if (overshoot.rejects(start, tile.coord, target.tile->coord, destination))
                return false;
            // Reserve one depth for the first relay before building the Crossbar path.
            const BackwardResolveKey key{target.tile->coord.x, target.tile->coord.y, target.dst_node};
            return allows_target(target, key, depth_limit - depth, cutoff);
        };
        // Check projected reachability before searching for a relay to this SRC.
        // Called by visitForwardJumpTargets() for each resolved JUMP.
        if (visitForwardJumpTargets(fpga::Device::current(), tile, src, usable, stopped))
            return true;
        if (projection->work)
            ++projection->work->skipped_bridged_exits;
        return false;
    };
    // Skip an indirect exit when every physical target is already excluded.
    // Called by searchForwardCrossbar() for projected routes.
    std::optional<absl::FunctionRef<bool(int)>> filter;
    if (projection)
        filter.emplace(allow_bridge);
    if (searchForwardCrossbar({&tile, type, arrival}, angle, excluded_sources,
                          root ? root_exclusions : empty_mask, !projection && !accept_transit && root && join_tile,
                          only_mapped_anchor, {depth_limit - depth, &cutoff}, depart, visit_terminal, stopped,
                          projection ? &state : nullptr, filter))
        return accept_transit || success;
    // A shared CBType can describe links for several neighboring Tile types.
    // Check the actual neighbor before spending any STEP depth or search states.
    if (type == fpga::CB_NODE_LOCAL && fixed_target && !join_tile && !trace_leases &&
        !projection && !accept_transit && !terminal_only && docking->hasLocalTerminal() && !stopped() &&
        fpga::Device::current().visitLocalTargets(tile, arrival, [](const fpga::TileLocalTarget &) { return true; }))
    {
        // Direct departures and ordinary terminals have already had their turn.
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
                (!placement_bounds || placement_bounds->contains(node.tile->coord)))
            {
                const auto before = fragments.size();
                RouteEndpoints::appendLocalEndpointEdges(path, LocalSearchDirection::output, fragments);
                const auto finish = [&]
                {
                    return docking->appendTerminal(*node.tile, node.type, node.node, false, false,
                        fragments, net_budget, {depth_limit - (depth - 1) - (path.size - 1), &cutoff});
                };
                // The terminal may extend the path inside the target Crossbar.
                // Called by withEndpointPathLeases() while all earlier nodes are held.
                if (withEndpointPathLeases(*path.parent, finish))
                    return SearchStep::done;
                fragments.resize(before);
            }
            return inputLocalReserved(*node.tile, node.node) ? SearchStep::stop : SearchStep::expand;
        };
        // Offer each remote terminal while the dedicated link is still on the stack.
        // Called by fastForwardSearch() inside the forward trace.
        const auto available = [&](const LocalNodePath &path, const LocalSearchNode &node)
        {
            if (stopped() || used() >= expansion_end ||
                !LocalSearchDepth{depth_limit - (depth - 1), &cutoff}.allows(path.size))
                return false;
            auto &next = *node.tile;
            if (path.node.tile != node.tile &&
                overshoot.rejects(start, path.node.tile->coord, next.coord, destination))
                return false;
            if (node.type == fpga::CB_NODE_LOCAL)
                return !next.cb.local_busy.nodes.testBit(node.node) && !next.isPinNodeLeased(node.node);
            return node.type == fpga::CB_NODE_JOINT && !next.cb.joint_busy.nodes.testBit(node.node) &&
                   !inputJointReserved(next, node.node);
        };
        // Admit free dedicated relays within this trace's STEP and overshoot limits.
        // Called by visitLocalPath() before descending to a JOINT or LOCAL.
        const LocalPathSearch links{.enter = enter, .available = available,
            .exhausted = [](const LocalNodePath &) {}, .count_root = false, .stopped = stopped};
        const auto before = fragments.size();
        if (fastForwardSearch(fpga::Device::current(), std::numeric_limits<int>::max(), links,
                              {{&tile, type, arrival}, nullptr}, *net_budget))
            return success = true;
        fragments.resize(before);
    }
    if (!success && !stopped())
        rememberExhaustion(tile.coord, type, arrival, depth);
    cancelled = cancelled || RouteSearchBudget::timedOut(net_budget);
    return success;
}
// Trace direct and bridged exits in angle order within the current root depth pass.
// Called by TraceRouteForward::run() and recursively by TraceRouteForward::traceForwardPath().

// Ask the caller for bounded Landing from a reached endpoint-window candidate.
// Called by TraceRouteForward::traceForwardPath().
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
// Accept the endpoint-window Landing only while the root search has time.
// Called by TraceRouteForward::traceForwardPath().

// Try this one LOCAL as an endpoint, leaving combinatorial completion to RouteEndpoints.
// Called by TraceRouteForward::traceForwardPath().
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
    if (docking->appendTerminal(tile, fpga::CB_NODE_LOCAL, local, false,
                                terminal_only, fragments, budget, depth) && !RouteSearchBudget::expired(budget))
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
// Called by TraceRouteForward::traceForwardPath().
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
// Divide the connection's Forward work among its starts and apply each start's own limit.
// Called by RouteDesign::sinkMoving(), traceMovingConnectionImpl(), try_held_cut() and Forward routing fixtures.

} // namespace pnr
