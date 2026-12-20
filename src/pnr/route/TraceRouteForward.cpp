#include "FastSearch.h"
#include "InputRepairBudget.h"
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
constexpr int ROUTE_POS_SOURCE = 0;
constexpr int ROUTE_POS_TRANSIT = 1;
constexpr int ROUTE_POS_FORK = 2;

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
// Called by TraceRouteForward::canFinishJump() and TraceRouteForward::fastSearch().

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
    fpga::Device::JumpTargetCursor cursor;
    fpga::TileJumpTarget target;
    while (fpga::Device::current().nextJumpTarget(tile, src, cursor, target))
        if (target.tile && isDestinationRouteTile(*target.tile, destination))
            return false;
    return true;
}

bool TraceRouteForward::canFinishJump(fpga::Tile &tile, int src,
                                      fpga::Coord aim, RouteSearchBudget *placement_budget) const
{
    fpga::Device::JumpTargetCursor cursor;
    fpga::TileJumpTarget target;
    while (fpga::Device::current().nextJumpTarget(tile, src, cursor, target))
    {
        if (target.tile && canGroundMarkedAnchor(*docking, *target.tile, aim, placement_budget))
            return true;
    }

    return false;
}
// Keep a marked JUMP if any resolved anchor can finish the connection.
// Called by TraceRouteForward::fastSearch().
// Each physical anchor can lead to a different Crossbar and packing result.

// Mark the SRC as a dead end after exhausting the eligible continuations at every anchor.
// Called by TraceRouteForward::recordDeadend(), with calls in fanout_gap_replay.cpp.
// Each physical anchor has its own destination Tile and node to mark or inspect.
//
// Only the next Tile's complete SRC mask can establish forward exhaustion.
bool TraceRouteForward::markDeadend(fpga::Tile &tile, int src)
{
    if (src < 0 || tile.cb.src_deadend.nodes.testBit(src))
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
        if ((eligible & ~target.tile->cb.src_deadend.nodes) != NodeMask{})
            return false;
    }

    if (!reached)
        return false;
    tile.cb.src_deadend.nodes.setBit(src);
    return true;
}

// Failure replay can read the marks that were visible to the original walk.
// Called by TraceRouteForward::fastSearch().
bool TraceRouteForward::markedForTransit(fpga::Tile &tile, int src) const
{
    if (!tile.cb.src_deadend.nodes.testBit(src))
        return false;
    const auto *replay = diagnostic ? diagnostic->deadend_replay : nullptr;
    return !replay || !replay->replaying ||
           !replay->learned.contains({&tile, fpga::CB_NODE_SRC, src});
}

// Report a newly learned mark without deriving it from failed placement probes.
// Called by TraceRouteForward::fastSearch().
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
// Called by TraceRouteForward::fastSearch().
void TraceRouteForward::rememberExhaustion(fpga::Coord coord,
                                           fpga::CBNodeNameType type,
                                           int node, size_t depth)
{
    if (!budget_exhausted && depth > exhausted_hop.depth)
        exhausted_hop = {coord, type, node, depth};
}

struct TraceRouteForward::TakeoffDistances
{
    absl::flat_hash_map<BackwardResolveKey, size_t, BackwardResolveKeyHash> hops;
    size_t covered = 0;
    bool exhausted = false;

    size_t minimum(BackwardResolveKey arrival) const
    {
        const auto found = hops.find(arrival);
        if (found != hops.end())
            return found->second;
        return exhausted ? std::numeric_limits<size_t>::max() : covered + 1;
    }
    // Read the shortest possible remaining JUMP count, including for an arrival outside the explored layers.
    // Called by TraceRouteForward::fastSearch() to skip continuations that cannot fit the current depth.

    void measure(BackwardResolveIndex &index, BackwardResolveKey anchor,
                 const fpga::Tile &driver, int output,
                 size_t hop_limit, size_t exam_limit, size_t &examined,
                 const RouteOvershoot &overshoot, absl::FunctionRef<bool()> stopped)
    {
        using namespace fpga;
        const Coord finish{anchor.x, anchor.y};
        std::vector<BackwardResolveKey> layer{anchor}, next_layer;
        absl::flat_hash_map<Tile *, std::array<NodeMask, CB_NODE_DST + 1>> seen;
        hops.emplace(anchor, 0);
        while (!layer.empty() && covered < hop_limit)
        {
            const size_t distance = covered + 1;
            for (const auto &arrival : layer)
            {
                if (examined == exam_limit || stopped() || !InputRepairBudget::expand())
                    return;
                ++examined;
                countRouteSearchExpansion(RouteSearchEngine::forward_join);
                const auto sources = resolveBackwardSources(index, arrival, true);
                if (!sources)
                    continue;
                const Coord reached{arrival.x, arrival.y};
                for (const auto &source : *sources)
                {
                    if (!source.tile || !source.tile->cb_type ||
                        overshoot.rejects(driver.coord, driver.coord, source.tile->coord, finish) ||
                        overshoot.rejects(driver.coord, source.tile->coord, reached, finish))
                        continue;
                    auto &tile = *source.tile;
                    auto &seen_nodes = seen[&tile];
                    const auto predecessors = [&](CBNodeNameType kind, int node)
                    {
                        if (stopped() || (kind == CB_NODE_LOCAL && &tile == &driver && node == output))
                            return SearchStep::done;
                        if (seen_nodes[kind].testBit(node) || congestionNodeMask(tile.cb, kind).testBit(node))
                            return SearchStep::stop;
                        seen_nodes[kind].setBit(node);
                        if (kind == CB_NODE_DST)
                        {
                            const BackwardResolveKey key{tile.coord.x, tile.coord.y, node};
                            if (hops.emplace(key, distance).second)
                                next_layer.push_back(key);
                            return SearchStep::stop;
                        }
                        return SearchStep::expand;
                    };
                    // Record every distinct free arrival feeding the current SRC.
                    // Called by localSearch() for each incoming JUMP in this distance layer.
                    if (localSearch(*tile.cb_type, LocalSearchDirection::input, CB_NODE_SRC, source.src, predecessors))
                        return;
                }
            }
            ++covered;
            layer.swap(next_layer);
            next_layer.clear();
        }
        exhausted = layer.empty();
    }
    // Measure the remaining JUMPs through the free graph until reaching the mapped driver output.
    // Called by TraceRouteForward::run() after the short exact Takeoff fails.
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
    fragments.clear();
    size_t queued = 0;
    if (diagnostic)
        diagnostic->begin_anchor(tile, type, node, prefix_size);
    if (!tile || !tile->cb_type || node < 0 || node >= CB_MAX_NODES ||
        (type == fpga::CB_NODE_DST && prefix_size == 0 &&
         !tile->cb.dst_busy.nodes.testBit(node)))
        return false;

    RouteSearchBudget budget{join_tile ? "fastSearchTakeoff" :
        engine == RouteSearchEngine::moving_destination ? "fastSearchMovingDestination" : "fastSearchForward"};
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
    TakeoffDistances distances;
    const TakeoffDistances *takeoff_distances = nullptr;
    const auto trace_root = [&](size_t depth_limit, bool &reached_limit, size_t expansion_end = 0)
    {
        return fastSearch(forward_origin ? *forward_origin : tile->coord,
                    aim, depth_target, queued, reentries, *tile, node, type, -1, 1,
                    share_arrival_visit ? 2 : 1, &budget, depth_limit,
                    expansion_end ? expansion_end : max_expansions,
                    reached_limit, false, first_jumps.limit ? &first_jumps : nullptr,
                    placement_bounds, takeoff_distances);
    };
    // Start a forward pass with the same root budget and active arrival.
    // Called at each hop limit for a Takeoff join, placement scan or fixed target searched forward.
    constexpr size_t short_takeoff_hops = 2;
    // Keep the held-sink bounds when guiding adjacent exact joins in the wider corridor.
    const bool short_takeoff = join_tile && limit > short_takeoff_hops &&
        (hop_step > short_takeoff_hops || join_tile == tile ||
         !overshoot.held_sink || *overshoot.held_sink == join_tile->coord ||
         overshoot.tiles == held_route_overshoot_tiles);
    const bool short_placed_takeoff = takeoff_landing && limit > short_takeoff_hops;
    const bool short_takeoff_pass = short_takeoff || short_placed_takeoff;
    constexpr size_t short_placement_hops = route_detail::initial_moving_placement_hops;
    const bool short_placement = placement_bounds &&
        engine == RouteSearchEngine::moving_destination &&
        max_expansions > route_detail::initial_moving_placement_states &&
        std::min(limit, hop_step) > short_placement_hops;
    // Find a close placement before a detour can consume the first anchor's allowance.
    if (short_takeoff_pass)
        trace_root(short_takeoff_hops, cutoff);
    else if (short_placement)
    {
        constexpr size_t nearby_placement_hops = 3;
        trace_root(nearby_placement_hops, cutoff);
        if (!success && cutoff && !cancelled)
            trace_root(short_placement_hops, cutoff);
    }
    if (short_placed_takeoff && cutoff && !success && !cancelled && first_jumps.limit != 0)
    {
        // Check short routes from every driver anchor before a deep pass on the first one.
        // Expansions spent in this pass still count against that anchor's full allowance.
        const size_t full_anchor_work = first_jumps.limit;
        const size_t short_anchor_work = std::min(full_anchor_work, route_detail::fixed_trace_budget);
        constexpr size_t first_placed_hops = 4;
        const size_t short_depth = std::min(limit, short_placement_hops);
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
    if (short_takeoff && !success && cutoff && !cancelled && join_incoming &&
        join_incoming->completeTopology())
    {
        const size_t remaining = max_expansions - expansions_used;
        size_t examined = 0;
        // Leave part of the current state allowance for validating the path forward.
        RouteSearchBudget::ProbeTimer timer;
        distances.measure(*join_incoming, {join_tile->coord.x, join_tile->coord.y, join_dst},
                          *tile, node, limit, remaining - remaining / 8, examined,
                          overshoot,
                          [&] { return timer.expired(&budget); });
        expansions_used += examined;
        if (examined != 0)
            takeoff_distances = &distances;
        if (diagnostic && diagnostic->decisions)
            *diagnostic->decisions << "TAKEOFF_DISTANCES examined=" << examined
                                   << " complete_hops=" << distances.covered << '\n';
    }
    constexpr size_t three_jump_takeoff = 3;
    if (short_takeoff && std::min(hop_step, limit) > three_jump_takeoff &&
        !success && cutoff && !cancelled)
    {
        // Check an outward turn followed by a return to the exact DST before
        // a longer corridor can consume the remaining Takeoff work.
        const size_t remaining = max_expansions - expansions_used;
        const size_t three_jump_work = std::min(remaining / 2, route_detail::fixed_trace_budget);
        if (three_jump_work)
            trace_root(three_jump_takeoff, cutoff, expansions_used + three_jump_work);
    }
    if (!success && !cancelled && (!short_takeoff_pass || cutoff))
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
        iterativeFastSearch(tile->coord, depth_target, limit, trace_deeper,
            [&] { return cancelled || RouteSearchBudget::expired(&budget); });
    }
    if (!success && !cancelled && expansions_used >= max_expansions)
        budget_exhausted = cancelled = true;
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
// Step a forward root's hop limit and resume Moving retries at the carried placement depth.
// Called by searchFreeTakeoffAnchor(), routeForwardToPlacement(), traceFixedConnection(), traceMovingConnection() and Forward replay tests.


bool TraceRouteForward::fastSearch(fpga::Coord start, fpga::Coord aim, fpga::Coord destination,
                             size_t &queued, ReentryCounts &reentries, fpga::Tile &tile, int arrival,
                             fpga::CBNodeNameType type, long long parent,
                             size_t depth, size_t same_tile_depth,
                             RouteSearchBudget *net_budget, size_t depth_limit, size_t expansion_end,
                             bool &cutoff, bool terminal_only, FirstJumpWork *first_jump_work,
                             const RoutePlacementBounds *placement_bounds,
                             const TakeoffDistances *takeoff_distances, bool share_direct_work,
                             bool *different_bridge_may_help, const TracePathLeases *trace_leases)
{
    if (!routeSearchHasStackRoom())
        return false;
    if (!RouteSearchBudget::enterExpansion(net_budget, depth == 1, expansions_used))
    {
        cancelled = true;
        return false;
    }
    const bool joins_suffix = join_tile == &tile && type == fpga::CB_NODE_DST && arrival == join_dst;
    auto *visited_tile = same_tile_depth == 1 && (!joins_suffix || RouteTileVisit::visits(tile) == 0)
        ? &tile : nullptr;
    std::optional<RouteTileVisit> visit(std::in_place, visited_tile);
    if (!visit->accepted)
    {
        ++tile_visit_rejects;
        return false;
    }
    const auto leave = [&] { visit.reset(); };
    const auto reenter = [&]
    {
        visit.emplace(visited_tile);
        return visit->accepted;
    };
    // Release and restore this Tile visit while the reached sink owns the call stack.
    // Called by TracePathLeases when folding a Forward placement candidate.
    const TracePathLeases visited{trace_leases, leave, reenter};
    trace_leases = docking->commit_reached_sink ? &visited : nullptr;

    // Sample the stage periodically during fast transit.
    if ((depth == 1 || (expansions_used & 255) == 0) && docking->searchStopped())
    {
        cancelled = true;
        return false;
    }
    if (expansions_used >= expansion_end && expansion_end < max_expansions)
        return false;
    if (expansions_used >= max_expansions ||
        (max_hops != std::numeric_limits<size_t>::max() &&
         !InputRepairBudget::expand()))
    {
        cancelled = true;
        budget_exhausted = !RouteSearchBudget::timedOut(net_budget);
        return false;
    }

    ++expansions_used;
    const size_t cursor = queued++;
    const bool root = depth == 1;
    const bool fork = root && type == fpga::CB_NODE_DST &&
                      tile.cb.dst_busy.nodes.testBit(arrival);
    if (!root && !joins_suffix && node_mask(tile, type).testBit(arrival))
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
                bool retry_position = false;
                return !RouteSearchBudget::expired(net_budget) &&
                    docking->commit_reached_sink(fragments, anchor, retry_position);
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
    const bool probe_terminal = terminal_within_bounds &&
        (!mapped || std::ranges::find(docking->terminal_tiles, &tile) != docking->terminal_tiles.end());
    bool lost_arrival = false;
    const auto try_terminal = [&](bool &retry_position)
    {
        if (diagnostic &&
            ((type == fpga::CB_NODE_DST && docking->canProbeSink(tile, net_budget)) ||
             (type == fpga::CB_NODE_LOCAL && docking->hasLocalTerminal() &&
              !tile.cb.local_busy.nodes.testBit(arrival))))
            diagnostic->before_probe(type, docking->hasLocalTerminal());
        if (!docking->appendTerminal(tile, type, arrival, fork, terminal_only, fragments, net_budget) ||
            RouteSearchBudget::expired(net_budget))
            return false;

        const bool arrival_was_leased = node_mask(tile, type).testBit(arrival);
        const auto finish_sink = [&]
        {
            const RouteSearchBudget::Pause pause{net_budget};
            if (RouteSearchBudget::expired(net_budget))
                return false;
            if (diagnostic && diagnostic->decisions)
                *diagnostic->decisions << "FORWARD_FOLD_SINK state=" << cursor << " anchor=" << anchor << '\n';
            return docking->commit_reached_sink(fragments, anchor, retry_position);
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
            node_mask(tile, type).testBit(arrival) != arrival_was_leased)
        {
            lost_arrival = true;
            retry_position = false;
            return false;
        }
        return false;
    };
    // Try a placement and undo its terminal fragments before another slot uses this arrival.
    // Called by localSearch() on the current fastSearch() path.
    if (probe_terminal)
    {
        if (localSearch(try_terminal))
            return true;
        if (cancelled || (trace_leases && !trace_leases->available) || lost_arrival)
            return false;
    }
    // enterExpansion() already checks transit. Recheck after a terminal callback.
    if (probe_terminal && RouteSearchBudget::expired(net_budget))
    {
        cancelled = true;
        return false;
    }

    // The caller checks its endpoint window before any fast exit is tried.
    const bool check_approach = !mapped || probe_terminal ||
        std::ranges::any_of(docking->terminal_tiles, [&](const auto *target)
        {
            return target && withinSearchWindow(tile.coord, target->coord, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
        });
    // Test each mapped sink independently before pausing for reverse Landing.
    // Called by fastSearch() on transit Tiles during a placed Forward trace.
    const auto approach = check_approach ? finishApproach(tile, type, arrival, terminal_only, cursor, net_budget)
                                         : RouteEndpoints::ApproachResult::continue_trace;
    if (approach == RouteEndpoints::ApproachResult::connected)
        return true;
    const bool only_mapped_anchor = approach == RouteEndpoints::ApproachResult::failed &&
        engine == RouteSearchEngine::moving_destination && type == fpga::CB_NODE_DST &&
        !docking->terminal_tiles.empty();
    if (approach != RouteEndpoints::ApproachResult::continue_trace && !only_mapped_anchor)
    {
        if (different_bridge_may_help &&
            approach == RouteEndpoints::ApproachResult::failed_without_departure)
            *different_bridge_may_help = false;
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
        cutoff = true;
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

    const auto masks = forwardSearchMasks(*tile.cb_type, type, arrival);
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
               (expansion_end < max_expansions && expansions_used >= expansion_end) ||
               probe_timer.expired(net_budget);
    };
    // Open placement already checks the complete local path from the root through localSearch().
    // A terminal accepted outside that callback would skip installation and incident routing.
    const bool probe_local_terminal = !docking->commit_reached_sink && terminal_within_bounds && docking->hasLocalTerminal() &&
        (docking->terminal_tiles.empty() ||
         std::ranges::find(docking->terminal_tiles, &tile) != docking->terminal_tiles.end());
    if (diagnostic)
        diagnostic->busy_exits(cursor, tile, masks.sources, -1, *this);
    auto *placement_budget = docking->sink_probe_mode == RouteEndpoints::SinkProbeMode::simple ? nullptr : net_budget;
    const auto follow_jump = [&](int src, const CrossbarPath *path, size_t limit, bool &pass_cutoff,
                                 size_t branch_end, bool exact_join_only = false,
                                 bool *retry_bridge = nullptr)
    {
        const bool marked = markedForTransit(tile, src);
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
        const bool typed_path = path && !(compact_pair || (compact_joint && !path->previous));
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

        fpga::Device::JumpTargetCursor anchors;
        fpga::TileJumpTarget target;
        const bool needs_mapped_anchor =
            only_mapped_anchor || (docking->require_mapped_last_anchor && depth == limit);
        while (!stopped() && (branch_end == expansion_end || expansions_used < branch_end) &&
               fpga::Device::current().nextJumpTarget(tile, src, anchors, target))
        {
            // Nested sink routing can claim a departure that the current cursor already enumerated.
            if (trace_leases && tile.cb.src_busy.nodes.testBit(src))
                break;
            const bool joins_exact = target.tile == join_tile && target.dst_node == join_dst;
            if (exact_join_only && !joins_exact)
                continue;
            if ((terminal_only && target.tile != &tile) ||
                (check_overshoot && overshoot.rejects(start, tile.coord, target.tile->coord, destination)) ||
                (marked && !canGroundMarkedAnchor(*docking, *target.tile, aim, placement_budget)))
                continue;
            if (takeoff_distances)
            {
                const auto remaining = takeoff_distances->minimum(
                    {target.tile->coord.x, target.tile->coord.y, target.dst_node});
                // An arrival outside the entire free component cannot become
                // reachable at a larger STEP. A partial measurement can.
                if (remaining == std::numeric_limits<size_t>::max())
                    continue;
                if (remaining > limit - depth)
                {
                    pass_cutoff = true;
                    continue;
                }
            }
            if (needs_mapped_anchor && std::ranges::find(docking->terminal_tiles, target.tile) ==
                docking->terminal_tiles.end())
            {
                pass_cutoff |= !only_mapped_anchor;
                continue;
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
                    continue;
                }
            }
            if (join_tile && RouteTileVisit::visits(*target.tile))
                ++reentries[target.tile];
            if (diagnostic)
                diagnostic->target(cursor, src, target);
            if (target.tile->cb.dst_busy.nodes.testBit(target.dst_node) && !joins_exact)
            {
                blocked(*target.tile, "forward_target_lease",
                        {{fpga::CB_NODE_DST, target.dst_node}});
                docking->recordBlockedArrival(*target.tile, target.dst_node);
                continue;
            }

            if (type == fpga::CB_NODE_DST && target.tile == &tile &&
                target.dst_node == arrival)
                continue;
            if (join_tile && depth == limit && !joins_exact)
            {
                // Only the exact DST can finish this pass. Keep the exit eligible at a larger depth.
                pass_cutoff = true;
                continue;
            }

            auto *landing = first_jump_work ? first_jump_work->landing : nullptr;
            auto *anchor_work = first_jump_work
                ? &first_jump_work->spent.try_emplace({src, target.tile, target.dst_node},
                    FirstJumpWork::Anchor{0, landing ? landing->per_anchor : 0}).first->second
                : nullptr;
            if (anchor_work && anchor_work->expanded >= first_jump_work->limit)
                continue;

            const size_t path_begin = fragments.size();
            LeaseScope leases{tile, diagnostic, *this};
            leases.lease(tile.cb.src_busy.nodes, src);
            if (!root || type == fpga::CB_NODE_DST)
                leases.lease(node_mask(tile, type), arrival);
            if (type == fpga::CB_NODE_SRC)
                append_arc(fragments, tile.coord, type, arrival, target.tile->coord,
                           fpga::CB_NODE_DST, target.dst_node);
            else if (typed_path || type == fpga::CB_NODE_JOINT)
            {
                const auto append_chain = [&](const auto &self, const CrossbarPath *step,
                                              fpga::CBNodeNameType next_type, int next_node) -> void
                {
                    if (step)
                    {
                        self(self, step->previous, step->bridge.type, step->bridge.node);
                        append_arc(fragments, tile.coord, step->bridge.type, step->bridge.node,
                                   tile.coord, next_type, next_node);
                    }
                    else
                    {
                        append_arc(fragments, tile.coord, type, arrival, tile.coord, next_type, next_node);
                        fragments.back().owns_from = root && type == fpga::CB_NODE_DST && !fork;
                    }
                };
                // Record the stack path in driver-to-sink order.
                // Called for typed Crossbar routes and recursively for every preceding bridge.
                append_chain(append_chain, path, fpga::CB_NODE_SRC, src);
                append_arc(fragments, tile.coord, fpga::CB_NODE_SRC, src,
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

            if (diagnostic)
            {
                diagnostic->descend(cursor, queued);
                diagnostic->jump(aim, tile, *target.tile, cursor, src, 0, depth);
            }

            const size_t jump_start = expansions_used;
            const size_t jump_end = anchor_work
                ? jump_start + std::min(first_jump_work->limit - anchor_work->expanded,
                                        branch_end - jump_start)
                : branch_end;
            bool jump_cutoff = false;
            bool retry_target = true;
            const size_t before_target = queued;
            // Alternative JOINT chains to the same anchor use the same Landing allowance.
            if (landing)
                landing->remaining = &anchor_work->landing_left;
            const auto advance = [&](const TracePathLeases *active_leases)
            {
                if (root && accept_first_jump && !(*accept_first_jump)(fragments))
                {
                    // A different internal path to this exit can leave the displaced route more options.
                    if (retry_bridge && path)
                        *retry_bridge = true;
                    return false;
                }
                return fastSearch(start, aim, destination, queued, reentries, *target.tile, target.dst_node,
                            fpga::CB_NODE_DST, cursor, depth + 1,
                            target.tile == &tile ? same_tile_depth + 1 : 1,
                            net_budget, limit, jump_end, jump_cutoff,
                            terminal_only || marked || only_mapped_anchor,
                            nullptr, placement_bounds ? &anchor_bounds : nullptr, takeoff_distances,
                            first_jump_work && first_jump_work->share_arrival_work,
                            retry_bridge ? &retry_target : nullptr, active_leases);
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
                auto &busy = node_mask(tile, type);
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
                : withTransitLeases(tile, path, [&] { return advance(nullptr); });
            if (retry_bridge && retry_target && queued != before_target)
                *retry_bridge = true;
            if (landing)
                landing->remaining = nullptr;
            if (anchor_work)
                anchor_work->expanded += expansions_used - jump_start;
            if (joined)
                return true;
            // A JUMP that spent its state allowance cannot justify increasing depth.
            const bool jump_exhausted = anchor_work && anchor_work->expanded >= first_jump_work->limit;
            pass_cutoff |= jump_cutoff && !jump_exhausted;
            if (jump_exhausted && diagnostic && diagnostic->decisions)
                *diagnostic->decisions << "FORWARD_TAKEOFF_LIMIT tile=(" << target.tile->coord.x
                    << ',' << target.tile->coord.y << ") dst=" << target.dst_node
                    << " limit=" << first_jump_work->limit << '\n';
            fragments.resize(path_begin);
        }
        pass_cutoff |= branch_end < expansion_end && expansions_used == branch_end;
        if (!stopped() && !exact_join_only)
            recordDeadend(tile, src, depth, cursor);
        return stopped();
    };
    // Follow physical exits and record whether another bridge can change an arrival's result.
    // Called by the SRC, ordered direct, and bridged phases of fastSearch().

    if (type == fpga::CB_NODE_SRC)
    {
        if (!stopped() && follow_jump(arrival, nullptr, depth_limit, cutoff, expansion_end))
            return success;
    }
    else
    {
        // Keep both direct passes in this frame to avoid an extra frame at every JUMP.
        const bool exact_first = root && join_tile;
        for (bool exact_join_only = exact_first;; exact_join_only = false)
        {
            FastSearchCursor direct;
            const auto sources = masks.sources & ~tile.cb.src_busy.nodes &
                                 ~(root ? root_exclusions : empty_mask);
            auto untried = sources;
            while (!stopped())
            {
                const int src = pnr::fastSearch(*tile.cb_type, angle, direct, sources);
                if (src < 0)
                    break;
                size_t branch_end = expansion_end;
                if (share_direct_work)
                {
                    untried.clearBit(src);
                    const size_t remaining = expansion_end - expansions_used;
                    // Leave some of this arrival's shallow allowance for later direct exits.
                    if (untried != empty_mask)
                        branch_end = expansions_used + std::min(remaining,
                            std::max(remaining / 2, depth_limit - depth + 1));
                }
                if (follow_jump(src, nullptr, depth_limit, cutoff, branch_end, exact_join_only))
                    return success;
            }
            if (!exact_join_only)
                break;
        }
    }
    if (only_mapped_anchor)
    {
        rememberExhaustion(tile.coord, type, arrival, depth);
        return false;
    }
    if (probe_local_terminal &&
        forEachSearchNode(*tile.cb_type, fpga::CB_NODE_LOCAL,
            masks.locals & ~(tile.cb.local_busy.nodes | tile.pin_state.leased_nodes),
            [&](int local)
            {
                return stopped() || ((type != fpga::CB_NODE_LOCAL || arrival != local) &&
                    tryLocalTerminal(tile, type, arrival, local, terminal_only, cursor, net_budget));
            }))
        return success;

    const auto follow_bridged = [&](size_t limit, bool &pass_cutoff)
    {
        const auto reentries_here = [&]
        {
            const auto found = reentries.find(&tile);
            return found == reentries.end() ? size_t{0} : found->second;
        };
        bool retry_bridge = true;
        return pnr::fastSearch(*tile.cb_type, angle, type, arrival,
            blockedTransitLocals(tile), tile.cb.joint_busy.nodes | fpga::packedInputJointReservations(tile),
            tile.cb.src_busy.nodes | (root ? root_exclusions : empty_mask),
            [&](int src, const CrossbarPath *path)
            {
                const size_t reentries_before_jump = join_tile ? reentries_here() : 0;
                retry_bridge = false;
                const bool finished = follow_jump(src, path, limit, pass_cutoff, expansion_end,
                                                  false, &retry_bridge);
                // A different bridge only changes LOCAL and JOINT leases in this Tile.
                // Preserve alternate paths if the suffix could have observed those leases.
                retry_bridge &= !join_tile || reentries_here() != reentries_before_jump;
                return finished;
            }, stopped, CrossbarTransit::bridged, [&] { return retry_bridge; });
    };
    // Enumerate internal paths only after exhausting the direct departures.
    // Called by the bridge phase with or without an aim coordinate.
    const size_t used_hops = depth - 1;
    const size_t remaining_hops = depth_limit - used_hops;
    if (root)
        follow_bridged(depth_limit, cutoff);
    else
    {
        iterativeFastSearch(tile.coord, destination, remaining_hops, [&](size_t limit, bool &pass_cutoff)
        {
            const bool joined = follow_bridged(used_hops + limit, pass_cutoff);
            cutoff |= pass_cutoff && limit == remaining_hops;
            return joined;
        }, stopped);
    }

    if (!success && !stopped())
        rememberExhaustion(tile.coord, type, arrival, depth);
    cancelled = cancelled || RouteSearchBudget::timedOut(net_budget);
    return success;
}
// Trace angle-ranked exits and probe mapped Landing only where its direct or reverse search can start.
// Called by TraceRouteForward::run() and recursively by TraceRouteForward::fastSearch().

// Ask the caller for bounded Landing from a reached endpoint-window candidate.
// Called by TraceRouteForward::fastSearch().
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
// Called by TraceRouteForward::fastSearch().

// Try this one LOCAL as an endpoint, leaving combinatorial completion to RouteEndpoints.
// Called by TraceRouteForward::fastSearch().
bool TraceRouteForward::tryLocalTerminal(fpga::Tile &tile,
                                         fpga::CBNodeNameType arrival_type,
                                         int arrival, int local,
                                         bool terminal_only, size_t cursor, RouteSearchBudget *budget)
{
    if (!docking->hasLocalTerminal())
        return false;
    const size_t path_begin = fragments.size();
    LeaseScope leases{tile, diagnostic, *this};
    const bool owns_arrival = cursor == 0 && arrival_type == fpga::CB_NODE_DST &&
                              !tile.cb.dst_busy.nodes.testBit(arrival);
    leases.lease(node_mask(tile, arrival_type), arrival);
    append_arc(fragments, tile.coord, arrival_type, arrival, tile.coord,
               fpga::CB_NODE_LOCAL, local);
    fragments.back().owns_from = owns_arrival;
    if (diagnostic && !tile.cb.local_busy.nodes.testBit(local))
        diagnostic->before_probe(fpga::CB_NODE_LOCAL, true);
    if (docking->appendTerminal(tile, fpga::CB_NODE_LOCAL, local, false,
                                terminal_only, fragments) && !RouteSearchBudget::expired(budget))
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
// Called by TraceRouteForward::fastSearch().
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
                        TakeoffLandingBudget *takeoff_landing)
{
    TraceRouteForward trace;
    trace.docking = &docking;
    trace.engine = engine;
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
    return trace;
}
// Divide the connection's Forward work among its starts and apply each start's own limit.
// Called by RouteDesign::sinkMoving() and traceMovingConnection() and the Forward routing fixtures.

} // namespace pnr

// Share angle-ranked candidate selection with Basic and Fanouts routing.
// No in-tree callers.
// The angle-ranked cursor yields one candidate SRC at a time.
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
    for (int src; (src = pnr::fastSearch(type, angle, cursor, allowed)) >= 0;)
    {
        if (src >= CB_MAX_NODES || type.dst_by_src.get(src).empty())
            unresolved.push_back(static_cast<uint16_t>(src));
        else
            active.push_back(static_cast<uint16_t>(src));
    }

    RouteDiagnostic::audit_candidates(type, from_type, from_node, angle,
                                             allowed, active, unresolved);
}
