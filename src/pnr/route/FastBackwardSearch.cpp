#include "TraceRouteBackward.h"
#include "FastSearchTree.h"
#include "RouteDiagnostic.h"
#include "Device.h"
#include "RouteEndpoints.h"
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
// Check whether a departure from a non-driver Tile has any physical ingress.
// Called by mayFeedTakeoffAnchor() for each immediate predecessor SRC.
bool mayFeedTakeoffSource(const BackwardResolveSource &source, const fpga::Tile &driver,
                          BackwardResolveIndex &index, RouteSearchBudget *budget)
{
    using namespace fpga;
    if (source.tile == &driver)
        return true;
    const auto &tile = *source.tile;
    const auto &local_incoming = index.incomingLocals();
    std::array<NodeMask, CB_NODE_DST + 1> visited;
    const auto may_feed = [&](CBNodeNameType type, int node)
    {
        if (!routeSearchHasStackRoom() || RouteSearchBudget::expired(budget))
            return SearchStep::done;
        if (visited[type].testBit(node))
            return SearchStep::stop;
        visited[type].setBit(node);

        const auto at = tile.coord;
        if (local_incoming.contains({at.x, at.y, type, node}))
            return SearchStep::done;
        if (type == CB_NODE_DST)
            return resolveBackwardSources(index, {at.x, at.y, node}, true) ? SearchStep::done : SearchStep::stop;
        return SearchStep::expand;
    };
    return visitAllLocalNodes(*tile.cb_type, LocalSearchDirection::input, CB_NODE_SRC, source.src, may_feed);
}

// Check whether an exact DST has an eligible physical ingress in the active lease view.
// Called by TraceRouteBackward::visitAllFastBackward() at the direction switch.
bool mayFeedTakeoffAnchor(const fpga::Tile &driver, const fpga::Tile &anchor, int dst,
                          BackwardResolveIndex &index, RouteSearchBudget *budget,
                          bool free_only, const RouteOvershoot &overshoot)
{
    if (!index.completeTopology() || &driver == &anchor)
        return true;

    const auto at = anchor.coord;
    const auto &local_incoming = index.incomingLocals();
    if (local_incoming.contains({at.x, at.y, fpga::CB_NODE_DST, dst}))
        return true;
    // Check every resolved predecessor against the live leases and Takeoff bounds.
    // Called by visitAllIncomingJumpsByAngle() when the exact DST has no dedicated LOCAL ingress.
    return visitAllIncomingJumpsByAngle(TraceRouteBackward::incomingJumps(index, anchor, dst), driver.coord - at,
                              [&](const auto &source, CrossbarTransit)
    {
        if (!source.tile)
            return false;
        // Landing can already have released the final SRC in this lease view.
        // The Takeoff being proved can release an occupied SRC only on the driver.
        if (source.tile->cb.src_busy.nodes.testBit(source.src) &&
            (free_only || source.tile != &driver))
            return false;
        return (!free_only || !overshoot.rejects(driver.coord, driver.coord,
                                                 source.tile->coord, anchor.coord)) &&
               mayFeedTakeoffSource(source, driver, index, budget);
    }, [] { return false; });
}

} // namespace

// Keep the ordinary held relocation pass in the original driver-to-sink corridor.
// Called by TraceRouteBackward::visitAllFastBackward() and TraceRouteBackward::tryBlockedTakeoff().
static bool outsideNarrowHeldCorridor(const RouteOvershoot &overshoot,
                                      const RoutePlacementBounds *placement_bounds,
                                      fpga::Coord source_hint, fpga::Coord tile)
{
    return placement_bounds && overshoot.held_sink && overshoot.tiles < held_route_overshoot_tiles &&
        jumpOvershootsTarget(*overshoot.held_sink, tile, source_hint, held_route_overshoot_tiles);
}

// Release the temporary occupancy of one backward hop.
// Called by the hop destructor and TracePathLeases.
// The acquired bits can belong to different occupancy masks.
void TraceRouteBackward::HopLeases::release()
{
    if (!leased)
        return;
    for (size_t i = 0; i < count; ++i)
        bits[i].mask->clearBit(bits[i].node);
    leased = false;
}

// Resume a rejected hop if nested routing left its temporary nodes free.
// Called by TracePathLeases on return from a rejected candidate.
// The acquired bits can belong to different occupancy masks.
bool TraceRouteBackward::HopLeases::reacquire()
{
    const auto acquired = std::span(bits).first(count);
    if (std::ranges::any_of(acquired, [](const auto &bit) { return bit.mask->testBit(bit.node); }))
        return false;
    for (const auto &bit : acquired)
        bit.mask->setBit(bit.node);
    leased = true;
    return true;
}

// Offer the reached Takeoff once and keep fixed placement information after refusal.
// Called by visitAllFastBackward() and tryBlockedTakeoff().
bool TraceRouteBackward::acceptReachedDriver(const BackwardTakeoffRoute &route,
                                            RouteSearchBudget *budget,
                                            const TracePathLeases *trace_leases)
{
    if (accept_route && !(*accept_route)(route.fragments))
        return false;
    if (!try_reached_driver)
        return true;
    const RouteSearchBudget::Pause pause{budget};
    if (RouteSearchBudget::expired(budget))
        return false;
    const bool accepted = trace_leases->withLiveLeases([&] { return (*try_reached_driver)(route); });
    if (!accepted && !fixed_driver_retrace)
    {
        // An attempted placement can move the driver away from its original Takeoff.
        fixed_driver_tiles = {};
        fixed_driver_position.reset();
    }

    return accepted;
}

// A fixed retrace can probe only the routing Tiles that expose the chosen driver.
// Called by TraceRouteBackward::visitAllFastBackward() and tryBlockedTakeoff() before pausing for placement.
// The mapped outputs can belong to several different Tiles with separate node banks.
static bool mayProbeDriverTile(const TraceRouteBackward &trace, const fpga::Tile &tile)
{
    return !trace.fixed_driver_retrace || trace.fixed_driver_tiles.empty() ||
           std::ranges::any_of(trace.fixed_driver_tiles, [&](const FixedDriverTakeoff &driver)
           {
               return driver.tile == &tile;
           });
}

// Check the intermediate Takeoff nodes after reserving one step for the JUMP.
// Called by visitAllFastBackward() and tryBlockedTakeoff() for free and occupied Takeoffs.
static bool takeoffFits(const BackwardTakeoffChoice &takeoff, LocalSearchDepth depth)
{
    return depth.allows(takeoff.local_edges.empty()
        ? size_t(takeoff.joint >= 0) + size_t(takeoff.joint2 >= 0)
        : takeoff.local_edges.size() - 1);
}

// Try occupied departures that fit the remaining depth and driver placement corridor.
// Called by TraceRouteBackward::visitAllFastBackward() before and after trying a predecessor.
bool TraceRouteBackward::tryBlockedTakeoff(
    fpga::Tile &arrival_tile, int arrival_dst, fpga::Coord source_hint,
    BackwardResolveIndex &index, BackwardTakeoffRoute &result,
    const TerminalIngress &ingress, RouteSearchBudget *probe_parent_budget,
    const RoutePlacementBounds *placement_bounds,
    const BackwardResolveSource *known_source, const TracePathLeases *trace_leases,
    LocalSearchDepth depth)
{
    if (!docking->blocked_driver_probe || !depth.allows(1))
        return false;
    --depth.remaining;
    const auto stopped = [&] { return docking->searchStopped() || (trace_leases && !trace_leases->available); };
    // Test a single source without restarting the incoming search.
    // Called for the known source or by visitAllIncomingJumpsByAngle().
    const auto try_source = [&](const BackwardResolveSource &candidate, CrossbarTransit)
    {
        const auto *source = &candidate;
        auto &tile = *source->tile;
        if (!known_source && !mayProbeDriverTile(*this, tile))
            return false;
        if (outsideNarrowHeldCorridor(overshoot, placement_bounds, source_hint, tile.coord))
            return false;
        if (fixed_driver_position &&
            overshoot.rejects(ingress.tile->coord, arrival_tile.coord, tile.coord,
                              *fixed_driver_position))
            return false;
        if (placement_bounds)
        {
            auto bounds = *placement_bounds;
            if (!bounds.narrow(ingress.tile->coord, arrival_tile.coord, tile.coord, overshoot.tiles) ||
                !bounds.contains(tile.coord))
                return false;
        }

        if (&tile != &arrival_tile && !RouteTileVisit::available(&tile))
            return false;
        // Offer this occupied Takeoff once before advancing the incoming JUMP.
        // Called by tryBlockedTakeoff() for each eligible source.
        const auto try_occupied_slot = [&]()
        {
            BackwardTakeoffChoice takeoff;
            {
                const RouteSearchBudget::Pause pause{probe_parent_budget};
                if ((!known_source && !docking->canPlaceIn(tile)) ||
                    !visitTakeoff(TakeoffBlockedPlacement{
                        tile, source->src, arrival_tile, arrival_dst, takeoff, docking->blocked_driver_probe}) ||
                    !takeoffFits(takeoff, depth))
                    return false;
            }

            writeSuffix(result.fragments, reverse_edges, ingress);
            prependTakeoff(result.fragments, {arrival_tile, arrival_dst, *source}, takeoff);
            result.source_tile = &tile;
            result.source_src = source->src;
            result.takeoff = takeoff;
            result.takeoff_needs_preemption = true;
            if (!acceptReachedDriver(result, probe_parent_budget, trace_leases))
            {
                result.fragments.clear();
                result.takeoff_needs_preemption = false;
                return false;
            }
            result.success = true;
            return true;
        };
        return try_occupied_slot();
    };
    if (known_source)
        return !stopped() && try_source(*known_source, CrossbarTransit::direct);
    return visitAllIncomingJumpsByAngle(incomingJumps(index, arrival_tile, arrival_dst),
                              source_hint - arrival_tile.coord, try_source, stopped);
}

// Check whether a mapped driver is within the five-Tile Takeoff window.
// Called by TraceRouteBackward::visitAllFastBackward().
// A fixed resource can expose its output on more than one routing Tile.
bool TraceRouteBackward::nearFixedDriver(const fpga::Tile &anchor) const
{
    for (const auto &driver : fixed_driver_tiles)
        if (driver.tile &&
            withinSearchWindow(anchor.coord, driver.tile->coord, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE))
            return true;
    return false;
}

// Join an exact reverse DST within the approach allowance and remaining root hops.
// Called by TraceRouteBackward::visitAllFastBackward() at the direction switch and while checking direct predecessors.
// A fixed endpoint can expose different output LOCALs on several routing Tiles.
bool TraceRouteBackward::tryForwardJoin(fpga::Tile &anchor, int dst,
                                               BackwardTakeoffRoute &result,
                                               const TerminalIngress &ingress,
                                               size_t &remaining_expansions,
                                               size_t *takeoff_work_left,
                                               RouteSearchBudget *root_budget,
                                               BackwardResolveIndex &index,
                                               size_t nearby_takeoff_limit,
                                               size_t takeoff_hops,
                                               BridgeTakeoffWork *bridge_work,
                                               const TracePathLeases *trace_leases,
                                               bool *hop_cutoff)
{
    if (takeoff_hops == 0)
        return false;

    TakeoffPathAccept accept_prefix;
    // Compare the complete candidate, including its Landing and Takeoff.
    // Called by visitTakeoff() at its exact reverse DST.
    if (accept_route)
        accept_prefix = [&](std::span<const fpga::Wire> prefix)
        {
            std::vector<fpga::Wire> route(prefix.begin(), prefix.end());
            route.insert(route.end(), reverse_edges.rbegin(), reverse_edges.rend());
            route.insert(route.end(), ingress.suffix.begin(), ingress.suffix.end());
            return (*accept_route)(route);
        };
    for (const auto &driver : fixed_driver_tiles)
    {
        if (!driver.tile)
            continue;
        const bool nearby = withinSearchWindow(anchor.coord, driver.tile->coord,
                                               fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
        if (!nearby)
        {
            const auto incoming = resolveBackwardSources(index, {anchor.coord.x, anchor.coord.y, dst}, true);
            if (!incoming || std::ranges::none_of(*incoming, [&](const auto &source)
                { return source.tile == driver.tile; }))
                continue;
        }
        // Charge each exact Takeoff to the backward root and any shared held-endpoint allowance.
        // Called for the free and occupied approaches in tryForwardJoin().
        const auto search_from_driver = [&](const FixedTakeoffPreemptionProbe &preempt)
        {
            const size_t per_join = nearby ? nearby_takeoff_limit : route_detail::full_search_states_per_hop;
            const size_t shared_limit = takeoff_work_left ? *takeoff_work_left : per_join;
            size_t per_driver_work = per_join;
            size_t *approach_work = &per_driver_work;
            if (bridge_work)
                approach_work = preempt ? &bridge_work->occupied : &bridge_work->free;
            const size_t allowance = std::min({remaining_expansions, shared_limit, *approach_work, per_join});
            if (allowance == 0)
                return false;
            size_t remaining = allowance;
            const RouteSearchBudget::Pause pause{root_budget};
            if (RouteSearchBudget::expired(root_budget))
                return false;
            TakeoffPathAccept finish_prefix;
            if (try_reached_driver)
                finish_prefix = [&](std::span<const fpga::Wire> prefix)
                {
                    BackwardTakeoffRoute candidate;
                    candidate.fragments.assign(prefix.begin(), prefix.end());
                    candidate.fragments.insert(candidate.fragments.end(), reverse_edges.rbegin(), reverse_edges.rend());
                    candidate.fragments.insert(candidate.fragments.end(), ingress.suffix.begin(), ingress.suffix.end());
                    markGraphArrivals(candidate.fragments);
                    const auto &first = candidate.fragments.front();
                    candidate.source_tile = driver.tile;
                    candidate.takeoff.local = first.type == fpga::Wire::WIRE_ROUTE_EDGE
                        ? first.from_node : first.local;
                    candidate.takeoff_needs_preemption = static_cast<bool>(preempt);
                    candidate.used_fixed_takeoff = candidate.success = true;
                    // The Forward approach has suspended its own leases before calling us.
                    return trace_leases->withLiveLeases([&] { return (*try_reached_driver)(candidate); });
                };
            // Stop the Forward approach when a rejected candidate changed its Backward suffix.
            // Called by the free and occupied Takeoff searches.
            const BackwardTakeoffCancel stop_join = [&]
            {
                return (trace_leases && !trace_leases->available) || docking->searchStopped();
            };

            // Prefer short free approaches and widen only when their depth cut off the search.
            // Called by search_from_driver() with one shared work allowance per approach.
            const auto try_join = [&]() -> bool
            {
                if (!nearby)
                    return visitTakeoff(TakeoffDirect{
                        {*driver.tile, driver.output_locals, anchor, dst, result.fragments, remaining},
                        index, &stop_join, accept_prefix, overshoot, finish_prefix,
                        takeoff_hops, hop_cutoff});
                const size_t increment = fastSearchStep(driver.tile->coord, anchor.coord);
                const size_t first_free_depth = increment < takeoff_hops
                    ? increment : takeoff_hops / 2 + takeoff_hops % 2;
                size_t limit = preempt ? takeoff_hops : first_free_depth;
                while (remaining && !stop_join() && !RouteSearchBudget::expired(root_budget))
                {
                    bool cutoff = false;
                    if (visitTakeoff(TakeoffNearby{
                            {*driver.tile, driver.output_locals, anchor, dst, result.fragments, remaining},
                            &stop_join, preempt, accept_prefix, &index, overshoot,
                            limit, finish_prefix, &cutoff}))
                        return true;
                    if (limit == takeoff_hops)
                    {
                        if (cutoff && hop_cutoff)
                            *hop_cutoff = true;
                        break;
                    }
                    if (!cutoff)
                        break;
                    limit = limit + std::min(increment, takeoff_hops - limit);
                }
                return false;
            };
            const bool joined = try_join();
            const size_t used = allowance - remaining;
            *approach_work -= used;
            remaining_expansions -= used;
            if (takeoff_work_left)
                *takeoff_work_left -= used;
            if (auto *capture = RouteCongestionTrace::current)
                capture->stream() << "FIXED_TAKEOFF_PROBE driver=(" << driver.tile->coord.x
                    << ',' << driver.tile->coord.y << ") anchor=(" << anchor.coord.x << ','
                    << anchor.coord.y << ") dst=" << dst << " expanded=" << used
                    << " preemption=" << static_cast<bool>(preempt) << " connected=" << joined
                    << " allowance=" << allowance << '\n';
            return joined;
        };
        const bool free_takeoff = search_from_driver({});
        if (!free_takeoff && trace_leases && !trace_leases->available)
            return false;
        const auto &preempt = docking->fixed_takeoff_preemption;
        if (!free_takeoff && (!nearby || !preempt || docking->searchStopped() || !search_from_driver(preempt)))
            continue;

        result.source_tile = driver.tile;
        const auto &first_edge = result.fragments.front();
        result.takeoff.local = first_edge.type == fpga::Wire::WIRE_ROUTE_EDGE
            ? first_edge.from_node : first_edge.local;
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
                if (edge.from != driver.tile->coord)
                    continue;
                if (edge.type == fpga::Wire::WIRE_CROSSBAR && edge.jump >= 0)
                {
                    result.source_src = edge.jump;
                    break;
                }
                if (edge.from_node_type == fpga::CB_NODE_SRC && edge.to_node_type == fpga::CB_NODE_DST)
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

// Narrow the retained origins to those that can include the predecessor within the current overshoot.
// Called before TraceRouteBackward::visitAllFastBackward() opens a retained predecessor's Crossbar.
bool TraceRouteBackward::RetainedBounds::narrow(fpga::Coord reached, fpga::Coord sink,
                                               int overshoot_tiles)
{
    // Limit one coordinate to anchors whose forward corridor includes the reached Tile.
    // Called for each axis by RetainedBounds::narrow().
    const auto axis = [overshoot_tiles](int reached, int sink, int &lowest, int &highest)
    {
        if (reached > sink + overshoot_tiles)
            lowest = std::max(lowest, reached - overshoot_tiles);
        else if (reached < sink - overshoot_tiles)
            highest = std::min(highest, reached + overshoot_tiles);
        return lowest <= highest;
    };
    return axis(reached.x, sink.x, lowest.x, highest.x) &&
           axis(reached.y, sink.y, lowest.y, highest.y);
}

// Check whether the exact retained origin can supply the complete suffix within the allowed corridor.
// Called by TraceRouteBackward::visitAllFastBackward() before accepting the retained route.
bool TraceRouteBackward::RetainedBounds::contains(fpga::Coord anchor) const
{
    return lowest.x <= anchor.x && anchor.x <= highest.x &&
           lowest.y <= anchor.y && anchor.y <= highest.y;
}

// Recognize a forward JUMP that crosses the fixed input and goes too far on the other side.
// Called by TraceRouteBackward::visitAllFastBackward() during Moving Trunks, including the unplaced driver search.
static bool crossesFixedSinkTooFar(fpga::Coord from, fpga::Coord to, fpga::Coord sink,
                                  const RouteOvershoot &overshoot)
{
    const auto crosses = [](int start, int end, int target, int allowance)
    {
        return (start < target && end > target + allowance) ||
               (start > target && end < target - allowance);
    };
    const bool rejected = crosses(from.x, to.x, sink.x, overshoot.tiles) ||
                          crosses(from.y, to.y, sink.y, overshoot.tiles);
    if (rejected && overshoot.wider_anchor_seen && !*overshoot.wider_anchor_seen &&
        !crosses(from.x, to.x, sink.x, held_route_overshoot_tiles) &&
        !crosses(from.y, to.y, sink.y, held_route_overshoot_tiles))
        *overshoot.wider_anchor_seen = true;
    return rejected;
}

// Pick a direct retained DST or order a free approach using live occupancy and active path marks.
// Called by TraceRouteBackward::visitAllFastBackward() for remote retained Landing with hops left.
// A DST can have multiple resolved incoming JUMPs whose locations and leases vary independently.
static int preferredRetainedPredecessor(
    fpga::Tile &tile, const NodeMask &direct_arrivals, const NodeMask &free_arrivals,
    const RouteAnchorOffsets &retained, fpga::Coord source_hint, fpga::Coord sink,
    int overshoot_tiles, BackwardResolveIndex &index, absl::FunctionRef<bool()> stopped,
    const BackwardTakeoffStateView *path_states)
{
    for (auto anchor = retained.lower_bound({&tile, 0});
         anchor != retained.end() && anchor->first.first == &tile; ++anchor)
        if (direct_arrivals.testBit(anchor->first.second))
            return anchor->first.second;

    int preferred = -1;
    int best_distance = std::numeric_limits<int>::max();
    // Compare live incoming JUMPs that lead into one free direct predecessor.
    // Called for each free direct DST by preferredRetainedPredecessor().
    // Each JUMP has a different physical origin, distance and lease.
    visitAllDestinationsByAngle(*tile.cb_type, nullptr, source_hint - tile.coord, free_arrivals, [&](int dst)
    {
        return visitAllIncomingJumpsByAngle(TraceRouteBackward::incomingJumps(index, tile, dst), source_hint - tile.coord,
                                  [&](const auto &source, CrossbarTransit)
        {
            if (!source.tile || source.tile->cb.src_busy.nodes.testBit(source.src) ||
                !RouteTileVisit::available(source.tile) ||
                jumpOvershootsTarget(source.tile->coord, tile.coord, sink, overshoot_tiles))
                return false;
            if (path_states)
            {
                const auto state = path_states->find(source.tile);
                if (state != path_states->end() && state->second.src_busy.nodes.testBit(source.src))
                    return false;
            }
            const auto distance = routeDistance(source.tile->coord, source_hint);
            if (distance < best_distance)
            {
                best_distance = distance;
                preferred = dst;
            }
            return false;
        }, stopped);
    }, stopped);
    return preferred;
}

// Write the active reverse edges and Landing in driver-to-sink order.
// Called by visitAllFastPathsToAnchor() and visitBackwardToTakeoff().
std::vector<fpga::Wire> BackwardArrival::suffix() const
{
    std::vector<fpga::Wire> path;
    TraceRouteBackward::writeSuffix(path, reverse_edges, ingress);
    markGraphArrivals(path);
    return path;
}

// Search incoming JUMPs and their bridges once per root depth pass.
// Called by IngressVisitor::operator(), visitBackwardFromLanding(), visitAllFastPathsToAnchor(),
// visitAllReplacementPaths(), visitAllBackwardComponentNodes() and recursively by visitAllFastBackward().
bool TraceRouteBackward::visitAllFastBackward(const BackwardRequest &request)
{
    if (const auto *component = std::get_if<std::reference_wrapper<const BackwardComponent>>(&request))
    {
        const auto &[index, from, links, enter, follow, jumps, max_jumps] = component->get();
        auto &tile = *from.tile;
        if (!tile.cb_type || from.node < 0 || from.node >= CB_MAX_NODES)
            return false;
        // A rejected child leaves the link status of its siblings unchanged.
        // Called by visitAllLocalNodes() after traversing the Crossbar predecessors of a node.
        const auto follow_links = [&](fpga::CBNodeNameType type, int node)
        {
            if (jumps >= max_jumps)
                return false;
            bool done = false;
            visitBackwardPhysicalSources(index, tile.coord, type, node,
                [&](fpga::Coord at, fpga::CBNodeNameType before, int input)
                {
                    if (done)
                        return;
                    auto child_links = links;
                    const auto action = follow({&tile, type, node}, at, before, child_links);
                    if (action != SearchStep::expand)
                    {
                        done = action == SearchStep::done;
                        return;
                    }
                    if (auto *source = fpga::Device::current().getTile(at.x, at.y))
                    {
                        const BackwardComponent next{index, {source, before, input}, child_links, enter, follow,
                                                     jumps + (before == fpga::CB_NODE_SRC), max_jumps};
                        done = visitAllFastBackward(std::cref(next));
                    }
                });
            return done;
        };
        return visitAllLocalNodes(*tile.cb_type, LocalSearchDirection::input, from.type, from.node,
            [&](fpga::CBNodeNameType kind, int id) { return enter(tile, kind, id, links, jumps); }, follow_links);
    }
    if (const auto *probe = std::get_if<IncomingJumps>(&request))
    {
        RouteSearchBudget budget{"fastBackwardSearch"};
        if (!RouteSearchBudget::enterSearch(&budget))
            return false;
        return visitAllIncomingJumpsByAngle(incomingJumps(probe->index, probe->tile, probe->dst), probe->angle,
            [&](const BackwardResolveSource &source, CrossbarTransit transit)
        {
            if (!budget.consumeState())
                return false;
            const RouteSearchBudget::Pause pause{&budget};
            return probe->visit(source, transit);
        }, [&] { return probe->stopped() || !budget.states_left || RouteSearchBudget::expired(&budget); });
    }
    const auto &[pass, arrival_tile, arrival_dst, step] = std::get<BackwardRoute>(request);
    auto *trace_leases = step.leases;
    if (!routeSearchHasStackRoom())
        return false;
    auto *entered_tile = step.entering_tile ? &arrival_tile : nullptr;
    std::optional<RouteTileVisit> visit(std::in_place, entered_tile);
    if (!visit->accepted)
    {
        ++pass.result.tile_visit_reject_count;
        return false;
    }

    const auto leave = [&] { visit.reset(); };
    // Restore the physical Tile visit only while the backward frame is active.
    // Called by TracePathLeases when a real driver candidate returns.
    const auto reenter = [&]
    {
        visit.emplace(entered_tile);
        return visit->accepted;
    };
    const TracePathLeases visited{trace_leases, leave, reenter};
    if (trace_leases)
        trace_leases = &visited;

    const bool fixed_takeoffs_only = !fixed_driver_tiles.empty() && !docking->hasDriver() &&
        !docking->blocked_driver_probe && !docking->placement_allowed;
    // With no placement work, poll stage cancellation at the same interval as enterExpansion().
    const bool at_root = step.depth == pass.landing_depth;
    const bool poll_stage = !fixed_takeoffs_only || at_root || (pass.result.expanded & 15u) == 0;
    step.stopped = step.remaining_expansions == 0 || (poll_stage && docking->searchStopped());
    if (pass.endpoint && !step.stopped && !InputRepairBudget::expand())
        step.stopped = pass.result.expansion_limit_reached = true;
    if (step.stopped || !RouteSearchBudget::enterExpansion(pass.root_budget, at_root, pass.result.expanded))
    {
        pass.result.expansion_limit_reached |= step.remaining_expansions == 0;
        retain_failure(pass.result, arrival_tile, arrival_dst, reverse_edges,
                       pass.ingress);
        return true;
    }

    --step.remaining_expansions;
    pass.result.free_terminal_ingress = true;
    ++pass.result.expanded;
    countRouteSearchExpansion(engine);
    debug_trace(pass.decisions, arrival_tile, arrival_dst, step.source_hint);
    const BackwardArrival arrival{&arrival_tile, arrival_dst, step.depth, reverse_edges, pass.ingress};
    if (pass.endpoint)
    {
        const auto action = pass.endpoint->enter(arrival);
        if (action != SearchStep::expand)
            return action == SearchStep::done;
    }

    if (retained_anchors)
    {
        const auto anchor = retained_anchors->find({&arrival_tile, arrival_dst});
        if (anchor != retained_anchors->end())
        {
            if (!step.retained_bounds->contains(arrival_tile.coord))
                return false;
            writeSuffix(pass.result.fragments, reverse_edges, pass.ingress);
            auto &first = pass.result.fragments.front();
            if (first.type == fpga::Wire::WIRE_CROSSBAR)
            {
                first.pos = route_detail::ROUTE_POS_FORK;
                first.owns_dst = false;
            }
            else
                first.owns_from = false;
            markGraphArrivals(pass.result.fragments);
            if (accept_route && !(*accept_route)(pass.result.fragments))
            {
                pass.result.fragments.clear();
                return false;
            }
            if (accept_retained_candidate)
            {
                const RouteSearchBudget::Pause pause{pass.root_budget};
                // Finish a reached retained Takeoff and refresh projected occupancy after rejection.
                // Called by this retained frame and by TracePathLeases for a joined driver.
                const auto finish = [&]
                {
                    const bool accepted = (*accept_retained_candidate)(anchor->second, pass.result.fragments);
                    if (!accepted && trace_leases && pass.path_states)
                        for (auto &[tile, state] : *pass.path_states)
                            state = tile->cb;
                    return accepted;
                };
                if (!(trace_leases ? trace_leases->withLiveLeases(finish) : finish()))
                {
                    pass.result.fragments.clear();
                    return false;
                }
            }
            pass.result.anchor_id = anchor->second;
            pass.result.source_tile = &arrival_tile;
            pass.result.completed_from_anchor = pass.result.success = true;
            return true;
        }
    }
    // The backward suffix and its forward Takeoff share the root STEP.
    const size_t takeoff_hops = pass.depth_limit - step.depth;
    const bool nearby_fixed_driver = nearFixedDriver(arrival_tile);
    if (pass.route_depth && !pass.route_depth->within_driver_hops(arrival_tile, takeoff_hops))
    {
        pass.cutoff = true;
        return false;
    }
    if (pass.route_depth && takeoff_hops && !nearby_fixed_driver)
    {
        const auto incoming = resolveBackwardSources(pass.index, {arrival_tile.coord.x, arrival_tile.coord.y,
                                                             arrival_dst}, true);
        if (incoming && !incoming->empty() &&
            std::ranges::none_of(*incoming, [&](const BackwardResolveSource &source)
            {
                return source.tile && pass.route_depth->within_driver_hops(*source.tile, takeoff_hops - 1);
            }))
        {
            pass.cutoff = true;
            return false;
        }
    }
    if (nearby_fixed_driver)
    {
        const bool bridge_has_work = !step.bridge_work || step.bridge_work->free ||
            (docking->fixed_takeoff_preemption && step.bridge_work->occupied);
        const bool can_join = bridge_has_work &&
            (!pass.takeoff_work_left || *pass.takeoff_work_left != 0) &&
            std::ranges::any_of(fixed_driver_tiles, [&](const auto &driver)
        {
            return driver.tile && withinSearchWindow(arrival_tile.coord, driver.tile->coord,
                         fpga::ROUTE_DIRECTION_SWITCH_DISTANCE) &&
                   mayFeedTakeoffAnchor(*driver.tile, arrival_tile, arrival_dst, pass.index,
                                        pass.root_budget, !docking->fixed_takeoff_preemption, overshoot);
        });
        if (can_join && !takeoff_hops)
        {
            pass.cutoff |= pass.depth_limit < pass.root_hop_limit;
            return false;
        }
        if (can_join && !RouteSearchBudget::expired(pass.root_budget) &&
            tryForwardJoin(arrival_tile, arrival_dst, pass.result, pass.ingress, step.remaining_expansions,
                           pass.takeoff_work_left, pass.root_budget, pass.index, pass.nearby_takeoff_limit, takeoff_hops,
                           step.bridge_work, trace_leases, pass.depth_limit < pass.root_hop_limit ? &pass.cutoff : nullptr))
            return true;
        if (step.remaining_expansions == 0 || docking->searchStopped())
        {
            step.stopped = true;
            pass.result.expansion_limit_reached = step.remaining_expansions == 0;
            retain_failure(pass.result, arrival_tile, arrival_dst, reverse_edges, pass.ingress);
            return true;
        }
        return false;
    }

    if (step.depth >= pass.depth_limit)
    {
        pass.cutoff = true;
        debug_depth_limit(pass.decisions, arrival_tile, arrival_dst, step.depth);
        retain_failure(pass.result, arrival_tile, arrival_dst, reverse_edges, pass.ingress);
        return false;
    }

    RouteSearchBudget::NodeProbeTimer probe_timer;
    const auto search_stopped = [&]
    {
        return step.stopped || (trace_leases && !trace_leases->available) ||
               probe_timer.expired(pass.root_budget);
    };
    const fpga::Coord destination = fixed_driver_position.value_or(step.source_hint);
    // A typed Landing ingress can start away from the held sink Crossbar.
    const fpga::Coord route_origin = overshoot.held_sink.value_or(pass.ingress.tile->coord);
    RouteOvershoot transit_overshoot = overshoot;
    transit_overshoot.held_sink.reset();
    RouteSearchBudget *probe_parent_budget =
        engine == RouteSearchEngine::moving_trunk ? pass.root_budget : nullptr;
    bool checked_direct_takeoff = false;
    // Check placement and enter visitAllLocalBackward() with the predecessor's heading and active leases.
    // Called synchronously by visitAllIncomingJumpsByAngle() for each source and transit phase.
    const auto follow = [&](const BackwardResolveSource &candidate, CrossbarTransit transit)
    {
        const auto *source = &candidate;
        if (pass.endpoint && !pass.endpoint->admit(arrival, candidate))
            return false;
        // Endpoint probes already counted the incoming JUMP before transit.
        if (!pass.endpoint && transit == CrossbarTransit::direct)
            ++pass.result.incoming_edges;
        auto &tile = *source->tile;
        if (outsideNarrowHeldCorridor(overshoot, step.placement_bounds, step.source_hint, tile.coord))
            return false;
        // A sparse endpoint view borrows live leases for Tiles without overrides.
        auto &state = pass.path_states && (!pass.endpoint || pass.path_states->contains(&tile))
            ? pass.path_states->try_emplace(&tile, tile.cb).first->second : tile.cb;
        if (retained_anchors && pass.decisions)
            *pass.decisions << "RETAINED_BACKWARD_SRC tile=(" << tile.coord.x << ',' << tile.coord.y
                       << ") src=" << source->src << " transit=" << static_cast<int>(transit)
                       << " busy=" << state.src_busy.nodes.testBit(source->src)
                       << " tile_visits=" << static_cast<int>(RouteTileVisit::visits(tile)) << '\n';
        if ((!fixed_driver_tiles.empty() || fixed_driver_position) &&
            transit_overshoot.rejects(route_origin, arrival_tile.coord, tile.coord, destination))
            return false;
        if (engine == RouteSearchEngine::moving_trunk &&
            crossesFixedSinkTooFar(tile.coord, arrival_tile.coord, route_origin, transit_overshoot))
            return false;
        RetainedBounds predecessor_bounds{};
        fpga::Coord predecessor_hint = step.source_hint;
        if (step.retained_bounds)
        {
            predecessor_bounds = *step.retained_bounds;
            // Check the new JUMP and its remaining retained origins under one overshoot bound.
            // Called for the active corridor and an eligible retry in visitAllFastBackward().
            const auto reaches_origin = [&](RetainedBounds &bounds, int allowance)
            {
                return !jumpOvershootsTarget(tile.coord, arrival_tile.coord, pass.ingress.tile->coord, allowance) &&
                       bounds.narrow(tile.coord, pass.ingress.tile->coord, allowance);
            };
            if (!reaches_origin(predecessor_bounds, overshoot.tiles))
            {
                if (overshoot.wider_anchor_seen && !*overshoot.wider_anchor_seen &&
                    !state.src_busy.nodes.testBit(source->src))
                {
                    auto wider_bounds = *step.retained_bounds;
                    *overshoot.wider_anchor_seen = reaches_origin(wider_bounds, held_route_overshoot_tiles);
                }
                if (pass.decisions)
                    *pass.decisions << "RETAINED_BACKWARD_OVERSHOOT tile=(" << tile.coord.x << ','
                               << tile.coord.y << ") src=" << source->src << '\n';
                return false;
            }

            if (!predecessor_bounds.contains(step.source_hint))
            {
                int closest = std::numeric_limits<int>::max();
                for (const auto &[anchor, route] : *retained_anchors)
                {
                    const auto origin = anchor.first->coord;
                    if (!predecessor_bounds.contains(origin))
                        continue;
                    const int distance = routeDistance(tile.coord, origin);
                    if (std::tie(distance, origin.x, origin.y) <
                        std::tie(closest, predecessor_hint.x, predecessor_hint.y))
                    {
                        closest = distance;
                        predecessor_hint = origin;
                    }
                }

                if (closest == std::numeric_limits<int>::max())
                    return false;
                if (pass.decisions)
                    *pass.decisions << "RETAINED_BACKWARD_HEADING tile=(" << tile.coord.x << ','
                               << tile.coord.y << ") aim=(" << predecessor_hint.x << ','
                               << predecessor_hint.y << ")\n";
            }
        }
        if (&tile != &arrival_tile && !RouteTileVisit::available(&tile))
        {
            ++pass.result.tile_visit_reject_count;
            return false;
        }

        RoutePlacementBounds predecessor_placement;
        if (step.placement_bounds)
        {
            predecessor_placement = *step.placement_bounds;
            if (!predecessor_placement.narrow(pass.ingress.tile->coord, arrival_tile.coord,
                                              tile.coord, transit_overshoot.tiles))
                return false;
        }

        const bool direct = transit == CrossbarTransit::direct;
        const bool src_busy = state.src_busy.nodes.testBit(source->src);
        const bool marked = arrival_tile.cb.dst_deadend.nodes.testBit(arrival_dst);
        if (!direct && (src_busy || (marked && !retained_anchors)))
            return false;

        bool placement_allowed = false;
        if (!pass.endpoint && direct && !fixed_takeoffs_only &&
            (!src_busy || docking->blocked_driver_probe || pass.result.blocked_reverse_cut.empty()))
        {
            // Charge bounds checks to the trace. Only a Moving placement
            // callback can suspend the parent timer inside canPlaceIn().
            placement_allowed = (!step.placement_bounds || predecessor_placement.contains(tile.coord)) &&
                                mayProbeDriverTile(*this, tile) &&
                                docking->canPlaceIn(tile, probe_parent_budget);
        }

        if (src_busy)
        {
            if (placement_allowed)
            {
                if (tryBlockedTakeoff(arrival_tile, arrival_dst, step.source_hint,
                                      pass.index, pass.result, pass.ingress, probe_parent_budget, nullptr, source, trace_leases,
                                      {pass.depth_limit - step.depth, &pass.cutoff}))
                    return true;
                docking->recordBackwardSourceBlock(pass.result, tile,
                                                   source->src);
            }

            return false;
        }

        if (!checked_direct_takeoff && direct &&
            std::ranges::any_of(fixed_driver_tiles, [&](const auto &driver) { return driver.tile == &tile; }))
        {
            checked_direct_takeoff = true;
            if (tryForwardJoin(arrival_tile, arrival_dst, pass.result, pass.ingress, step.remaining_expansions,
                               pass.takeoff_work_left, pass.root_budget, pass.index, pass.nearby_takeoff_limit, takeoff_hops, nullptr, trace_leases))
                return true;
            if (step.remaining_expansions == 0 || docking->searchStopped())
            {
                step.stopped = true;
                pass.result.expansion_limit_reached = step.remaining_expansions == 0;
                retain_failure(pass.result, arrival_tile, arrival_dst, reverse_edges, pass.ingress);
                return true;
            }
        }

        if (direct && marked && !placement_allowed && !retained_anchors)
        {
            ++pass.result.failure_cache_hits;
            return false;
        }

        // Complete one free Takeoff with the current reverse path held on the stack.
        // Called by backward visitAllFastBackward() once per eligible incoming SRC.
        const auto try_free_slot = [&]()
        {
            BackwardTakeoffChoice takeoff;
            bool accepted = false;
            if (placement_allowed)
            {
                ++pass.result.probe_calls;
                {
                    const RouteSearchBudget::Pause pause{probe_parent_budget};
                    accepted = visitTakeoff(TakeoffPlacement{
                        tile, source->src, takeoff, docking->driver_probe});
                }

                RouteSearchBudget::expired(pass.root_budget);
                if (docking->searchStopped())
                {
                    step.stopped = true;
                    retain_failure(pass.result, arrival_tile, arrival_dst, reverse_edges, pass.ingress);
                    return true;
                }
                debug_probe(pass.decisions, tile, source->src, accepted);
            }

            if (accepted && takeoff.local >= 0 &&
                takeoffFits(takeoff, {pass.depth_limit - step.depth - 1, &pass.cutoff}) &&
                canUsePhysicalJump(state, takeoff.local, source->src,
                                   takeoff.joint, takeoff.joint2, true))
            {
                writeSuffix(pass.result.fragments, reverse_edges, pass.ingress);
                prependTakeoff(pass.result.fragments, {arrival_tile, arrival_dst, *source}, takeoff);
                pass.result.source_tile = &tile;
                pass.result.source_src = source->src;
                pass.result.takeoff = takeoff;
                if (acceptReachedDriver(pass.result, probe_parent_budget, trace_leases))
                {
                    pass.result.success = true;
                    return true;
                }
                pass.result.fragments.clear();
            }
            return false;
        };
        if (placement_allowed && try_free_slot())
            return true;
        if (search_stopped())
            return false;

        if (placement_allowed &&
            tryBlockedTakeoff(arrival_tile, arrival_dst, step.source_hint,
                              pass.index, pass.result, pass.ingress, probe_parent_budget, nullptr, source, trace_leases,
                              {pass.depth_limit - step.depth, &pass.cutoff}))
            return true;

        if (marked && !retained_anchors)
            return false;

        const auto *masks = reverseMasks(pass.index, *tile.cb_type);
        if (!masks)
            return false;
        const auto &direct_arrivals = masks->source_dsts.get(source->src).nodes;
        // The exact final JUMP was already offered to the endpoint probe.
        // A transit predecessor still needs one more JUMP from the departure Tile.
        const auto *departure = pass.endpoint ? pass.endpoint->departure : nullptr;
        if (departure && step.depth + 1 == pass.depth_limit)
        {
            pass.cutoff |= tile.cb_type->dsts_reaching_src.get(source->src).nodes != NodeMask{} ||
                      masks->source_joints.get(source->src).nodes != NodeMask{};
            return false;
        }
        if (retained_anchors && step.depth + 1 == pass.depth_limit && fixed_driver_tiles.empty() &&
            !docking->hasDriver() && !docking->blocked_driver_probe)
        {
            const auto first = retained_anchors->lower_bound({&tile, 0});
            if (first == retained_anchors->end() || first->first.first != &tile)
            {
                // A deeper pass can use this Tile for transit.
                pass.cutoff |= direct
                    ? (direct_arrivals & ~state.dst_busy.nodes) != NodeMask{}
                    : masks->source_locals.get(source->src).nodes != NodeMask{} ||
                      masks->source_joints.get(source->src).nodes != NodeMask{};
                return false;
            }
        }
        NodeMask blocked_locals, blocked_joints;
        if (transit == CrossbarTransit::bridged)
        {
            blocked_joints = state.joint_busy.nodes | tile.cb.joint_dst_deadend.nodes |
                             fpga::packedInputJointReservations(tile);
            blocked_locals = blockedTransitLocals(tile);
            if (pass.path_states)
                blocked_locals |= state.local_busy.nodes;
        }
        // Alternate LOCAL/JOINT chains to one DST share the work for that Takeoff.
        const bool share_bridge_work = transit == CrossbarTransit::bridged &&
            fixed_driver_tiles.size() == 1 && nearFixedDriver(tile);
        int bridge_dst = -1;
        BridgeTakeoffWork approach_work{0, 0};
        const bool remote_retained = direct && retained_anchors &&
            !withinSearchWindow(pass.ingress.tile->coord, predecessor_hint, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
        auto untried_direct_arrivals = remote_retained
            ? direct_arrivals & ~state.dst_busy.nodes : NodeMask{};
        // Test a predecessor and restore its temporary path and leases on every return.
        // Called by visitAllFastBackward() for the preferred approach and by visitAllLocalBackward() for transit.
        const auto visit_predecessor = [&](int dst, const CrossbarPath *path)
        {
            const size_t next_depth = step.depth + 1 + (path ? path->depth : 0);
            if (departure && next_depth + 1 >= pass.depth_limit)
            {
                if (next_depth == pass.depth_limit)
                {
                    pass.cutoff = true;
                    return false;
                }
                const auto *directions = backwardDirections(pass.index, tile);
                if (directions && !directions->get(fpga::CBType::hopDirectionIndex(
                            departure->coord - tile.coord)).nodes.testBit(dst))
                {
                    pass.cutoff = true;
                    return false;
                }
            }
            if (share_bridge_work && dst != bridge_dst)
            {
                bridge_dst = dst;
                constexpr size_t per_approach = route_detail::full_search_states_per_hop;
                approach_work = {per_approach, per_approach};
            }

            const bool occupied_dst = state.dst_busy.nodes.testBit(dst);
            const bool retained_dst = retained_anchors && retained_anchors->contains({&tile, dst});
            if (retained_anchors && pass.decisions)
                *pass.decisions << "RETAINED_BACKWARD_PREDECESSOR dst=" << dst
                           << " busy=" << occupied_dst << " retained=" << retained_dst << '\n';
            // Both anchor checks may invoke the Moving packing callback.
            if (!pass.endpoint && occupied_dst && !retained_dst && !docking->blocked_driver_probe)
            {
                if (!fixed_takeoffs_only && pass.result.blocked_reverse_cut.empty())
                {
                    const RouteSearchBudget::Pause pause{probe_parent_budget};
                    docking->recordBackwardDstBlock(pass.result, tile, dst, pass.index);
                }
                return false;
            }
            if (!pass.endpoint && !retained_anchors && tile.cb.dst_deadend.nodes.testBit(dst) &&
                !nearFixedDriver(tile))
            {
                const RouteSearchBudget::Pause pause{fixed_takeoffs_only ? nullptr : probe_parent_budget};
                if (fixed_takeoffs_only || !docking->canPlaceAtReverseAnchor(tile, dst, pass.index))
                {
                    ++pass.result.failure_cache_hits;
                    return false;
                }
            }

            if (!pass.endpoint && next_depth == pass.depth_limit && !occupied_dst && !retained_dst)
            {
                // Both fixed and movable outputs need one more JUMP to reach this DST.
                // An existing branch can join here without another JUMP.
                pass.cutoff = true;
                return false;
            }

            const size_t path_size = reverse_edges.size();
            const on_return restore_reverse_path([&] { reverse_edges.resize(path_size); });
            HopLeases leases;
            leases.lease(state.src_busy.nodes, source->src);
            leases.lease(state.dst_busy.nodes, dst);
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
                appendRouteEdge(reverse_edges, tile.coord, fpga::CB_NODE_SRC, source->src,
                    arrival_tile.coord, fpga::CB_NODE_DST, arrival_dst);
                reverse_edges.back().route_jump = source->route_jump;
                // The preceding fragment identifies the next node toward the sink.
                // Called for typed reverse transit and recursively for each bridge.
                const auto write_arcs = [&](const auto &self, const CrossbarPath *step) -> void
                {
                    if (!step)
                        return;
                    self(self, step->previous);
                    const auto destination = reverse_edges.back().from_node_type;
                    const auto id = reverse_edges.back().from_node;
                    appendRouteEdge(reverse_edges, tile.coord, step->bridge.type, step->bridge.node,
                        tile.coord, static_cast<fpga::CBNodeNameType>(destination), id);
                };
                write_arcs(write_arcs, path);
                appendRouteEdge(reverse_edges, tile.coord, fpga::CB_NODE_DST, dst, tile.coord,
                    path->bridge.type, path->bridge.node);
            }

            if (pass.endpoint)
            {
                const BackwardArrival predecessor{&tile, dst, next_depth, reverse_edges, pass.ingress};
                const auto action = pass.endpoint->predecessor(predecessor, occupied_dst);
                if (action != SearchStep::expand || occupied_dst)
                    return action == SearchStep::done;
            }
            untried_direct_arrivals.clearBit(dst);
            const size_t hops_left = pass.depth_limit - next_depth + 1;
            // Reserve work for later predecessors on large branches. Once the active branch
            // has only one short trace left, let deeper forks spend it without subdividing again.
            const bool share_retained_work =
                (!step.retained_branch_has_work_share || step.remaining_expansions > route_detail::fixed_trace_budget) &&
                remote_retained && !retained_dst && hops_left > 1 &&
                untried_direct_arrivals != NodeMask{} && step.remaining_expansions > hops_left;
            const size_t branch_allowance = share_retained_work
                ? std::max(hops_left, step.remaining_expansions / 2) : 0;
            size_t branch_work = branch_allowance;
            bool branch_stopped = false;
            // Enter the next physical Tile and pass its temporary lease chain.
            // Called for direct and bridged backward transit.
            const auto advance = [&](const TracePathLeases *leases)
            {
                if (occupied_dst && !retained_dst)
                    return tryBlockedTakeoff(tile, dst, step.source_hint, pass.index, pass.result, pass.ingress,
                        probe_parent_budget, step.placement_bounds ? &predecessor_placement : nullptr,
                        nullptr, leases, {pass.depth_limit - next_depth, &pass.cutoff});
                const BackwardStep next{.source_hint = predecessor_hint,
                    .stopped = share_retained_work ? branch_stopped : step.stopped,
                    .remaining_expansions = share_retained_work ? branch_work : step.remaining_expansions,
                    .depth = next_depth, .entering_tile = &tile != &arrival_tile,
                    .retained_bounds = step.retained_bounds ? &predecessor_bounds : nullptr,
                    .placement_bounds = step.placement_bounds ? &predecessor_placement : nullptr,
                    .retained_branch_has_work_share = step.retained_branch_has_work_share || share_retained_work,
                    .bridge_work = share_bridge_work ? &approach_work : nullptr, .leases = leases};
                return visitAllFastBackward(BackwardRoute{pass, tile, dst, next});
            };
            // Keep each typed bridge lease in its recursive frame and suspend it for a real move.
            // Called by visit_predecessor() and recursively for each bridge node.
            const auto follow_bridge = [&](const auto &self, const CrossbarPath *bridge,
                                           const TracePathLeases *parent) -> bool
            {
                if (!bridge)
                    return advance(parent);
                if (!routeSearchHasStackRoom())
                    return false;
                HopLeases relay;
                relay.lease(RouteEndpoints::terminalMask(state, bridge->bridge.type), bridge->bridge.node);
                const auto release = [&] { relay.release(); };
                const auto reacquire = [&] { return relay.reacquire(); };
                const TracePathLeases scope{parent, release, reacquire};
                return self(self, bridge->previous, &scope);
            };
            const auto release = [&] { leases.release(); };
            const auto reacquire = [&] { return leases.reacquire(); };
            const TracePathLeases scope{trace_leases, release, reacquire};
            const bool joined_branch = trace_leases ? follow_bridge(follow_bridge, path, &scope)
                : withTransitLeases(state, path, [&] { return advance(nullptr); });
            bool exhausted_share = false;
            if (share_retained_work)
            {
                step.remaining_expansions -= branch_allowance - branch_work;
                exhausted_share = branch_stopped && branch_work == 0 && !docking->searchStopped();
                step.stopped = branch_stopped && !exhausted_share;
                if (exhausted_share)
                    pass.result.expansion_limit_reached = false;
            }
            return joined_branch && !exhausted_share;
        };

        int preferred = -1;
        if (remote_retained && step.depth + 1 < pass.depth_limit)
            preferred = preferredRetainedPredecessor(tile, direct_arrivals, untried_direct_arrivals,
                *retained_anchors, predecessor_hint, pass.ingress.tile->coord, overshoot.tiles, pass.index,
                search_stopped, pass.path_states);
        else if (direct && pass.endpoint && pass.endpoint->preferred_tile == &tile &&
                 pass.endpoint->preferred_dst >= 0 &&
                 direct_arrivals.testBit(pass.endpoint->preferred_dst) &&
                 !state.dst_busy.nodes.testBit(pass.endpoint->preferred_dst))
            preferred = pass.endpoint->preferred_dst;
        if (remote_retained && preferred >= 0 && pass.decisions && !search_stopped())
            *pass.decisions << "RETAINED_BACKWARD_PREFERRED tile=(" << tile.coord.x << ',' << tile.coord.y
                       << ") dst=" << preferred << '\n';
        const bool check_local_paths = pass.endpoint && transit == CrossbarTransit::bridged &&
            (masks->source_locals.get(source->src).nodes != NodeMask{} ||
             masks->source_joints.get(source->src).nodes != NodeMask{});
        if (check_local_paths)
            blocked_locals = ~NodeMask{};
        if (preferred >= 0 && !search_stopped() && visit_predecessor(preferred, nullptr))
            return true;
        const LocalSearchDepth remaining{pass.depth_limit - step.depth - 1, &pass.cutoff};
        if (visitAllBackwardTransit(*tile.cb_type, *masks, backwardDirections(pass.index, tile),
                predecessor_hint - tile.coord, source->src, blocked_locals, blocked_joints,
                [&](int dst, const CrossbarPath *path)
                {
                    return dst != preferred && visit_predecessor(dst, path);
                }, search_stopped, transit, remaining))
            return true;
        if (transit == CrossbarTransit::bridged && !search_stopped())
        {
            const auto unchecked = masks->source_joints.get(source->src).nodes & ~blocked_joints;
            // Check each exhausted JOINT against the incoming links before learning a deadend.
            // Called by visitAllSearchNodes() after direct and bridged predecessors failed.
            visitAllSearchNodes(*tile.cb_type, fpga::CB_NODE_JOINT, unchecked, [&](int joint)
            {
                if (search_stopped())
                    return true;
                if (masks->joint_dsts.get(joint).nodes == NodeMask{})
                    markJointDstDeadend(tile, joint, &pass.index, pass.root_budget);
                return false;
            });
        }
        if (!check_local_paths || !pass.root_budget)
            return false;
        const auto stopped_local = [&] { return search_stopped() || docking->searchStopped(); };
        // Verify deadends across dedicated links only for the live Crossbar.
        // Called by visitAllLocalBackward() after exhausting a JOINT.
        const auto exhausted_joint = [&](int joint)
        {
            if (&state == &tile.cb)
                markJointDstDeadend(tile, joint, &pass.index, pass.root_budget);
        };
        return visitAllLocalBackward(TakeoffViaLocal{tile, source->src, state, *masks,
            blockedTransitLocals(tile, &state) | tile.pin_state.leased_nodes,
            fpga::packedInputJointReservations(tile), *pass.root_budget, stopped_local,
            exhausted_joint, visit_predecessor, remaining});
    };
    const auto incoming = incomingJumps(pass.index, arrival_tile, arrival_dst);
    if (pass.endpoint)
    {
        // Test all possible terminal connections before extending the suffix.
        const auto probe = [&](const BackwardResolveSource &source, CrossbarTransit)
        {
            return pass.endpoint->admit(arrival, source) && pass.endpoint->probe(arrival, source);
        };
        if (visitAllIncomingJumpsByAngle(incoming, step.source_hint - arrival_tile.coord, probe, search_stopped))
            return true;
        if (arrival_tile.cb.dst_deadend.nodes.testBit(arrival_dst))
        {
            ++pass.result.failure_cache_hits;
            return false;
        }
    }
    if (visitAllIncomingJumpsByAngle(incoming,
                           step.source_hint - arrival_tile.coord, follow, search_stopped, CrossbarTransit::all))
        return true;

    if (pass.endpoint)
        return false;
    if (!retained_anchors && !search_stopped() && markDeadend(arrival_tile, arrival_dst, pass.index))
        ++pass.result.failed_states;
    retain_failure(pass.result, arrival_tile, arrival_dst, reverse_edges, pass.ingress);
    return false;
}

} // namespace pnr
