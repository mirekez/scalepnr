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
constexpr int ROUTE_POS_TRANSIT = 1;

// Identify persistent reverse marks in focused routing failure reproductions.
// Called by TraceRouteBackward::markDeadend().
void logBackwardDeadend(const fpga::Tile &tile, int dst)
{
    if (std::getenv("SCALEPNR_DEBUG_BACKWARD_DEADEND"))
        std::fprintf(stderr, "BACKWARD_DEADEND tile=(%d,%d) dst=%d\n",
                     tile.coord.x, tile.coord.y, dst);
}

bool hasExternalLanding(const RouteEndpoints &endpoints, fpga::Tile &sink, const NodeMask &pins,
                          const NodeMask &reserved_joints, const BackwardResolveIndex &index)
{
    using namespace fpga;
    const auto &incoming = index.incomingLocals();
    if (incoming.empty())
        return false;
    std::array<NodeMask, CB_NODE_DST + 1> visited;
    const auto free_local = [&](Tile &tile, int local)
    {
        return !endpoints.driverState(tile).local_busy.nodes.testBit(local) &&
            !tile.isPinNodeLeased(local) &&
            ((&tile == &sink && pins.testBit(local)) || !inputLocalReserved(tile, local));
    };
    // Check the live LOCAL leases and whether this pin belongs to a different packed input.
    // Called by the sink Crossbar walk and its incoming LOCAL link check.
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
            if (visitIncomingLocalLinks(index, sink.coord, type, node, [&](const LocalSearchNode &source)
                {
                    return source.tile == &sink ? self(self, source.node) : free_local(*source.tile, source.node);
                }))
                return SearchStep::done;
            return SearchStep::expand;
        };
        return traverseLocalNodes(*sink.cb_type, LocalSearchDirection::input, CB_NODE_LOCAL, pin, enter);
    };
    // Follow resolved LOCAL links that also begin in this Crossbar.
    // Called for each mapped pin and recursively for a linked LOCAL.
    return visitSearchNodes(*sink.cb_type, CB_NODE_LOCAL, pins, [&](int pin) { return follow(follow, pin); });
}
// Detect when fixed Landing can leave the sink Crossbar through resolved LOCAL links.
// Called by TraceRouteBackward::run() when choosing the scope of STEP depth ordering.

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
    return traverseLocalNodes(*tile.cb_type, LocalSearchDirection::input, CB_NODE_SRC, source.src, may_feed);
}
// Check whether a departure from a non-driver Tile has any physical ingress.
// Called by mayFeedTakeoffAnchor() for each immediate predecessor SRC.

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
    return visitIncomingJumpsByAngle(TraceRouteBackward::incomingJumps(index, anchor, dst), driver.coord - at,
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
    // Check every resolved predecessor against the live leases and Takeoff bounds.
    // Called by visitIncomingJumpsByAngle() when the exact DST has no dedicated LOCAL ingress.
}
// Check whether an exact DST has an eligible physical ingress in the active lease view.
// Called by TraceRouteBackward::traceBackwardPath() at the direction switch.

} // namespace

// Read the immutable direction views prepared for a reverse hop.
// Called by TraceRouteBackward::traceBackwardPath().
const DirectionMasks *TraceRouteBackward::backwardDirections(
    const BackwardResolveIndex &index, const fpga::Tile &tile)
{
    return index.incomingDirections(tile);
}

// Borrow the loaded incoming JUMPs, or use the index for bounded and synthetic topology.
// Called by isDeadend(), markDeadend(), traceBackwardPath(), tryBlockedTakeoff(), endpoint joins and replacement search.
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
// Called by TraceRouteBackward::traceBackwardPath().
const BackwardCrossbarMasks *
TraceRouteBackward::reverseMasks(const BackwardResolveIndex &index,
                      const fpga::CBType &type)
{
    return index.reverseMasks(type);
}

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
// Check predecessor Tiles in stored order using the loaded row or the fixture index.
// Called by TraceRouteBackward::isDeadend() and TraceRouteBackward::markDeadend().
// Each JUMP resolves to a Tile with its own coordinates and persistent deadend mask.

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
// Keep a marked DST usable when an incoming JUMP starts at the driver or its routing Tile.
// Called by backward_dst_deadends_regression().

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
// Mark a DST only when at least one predecessor exists and all their eligible DSTs are marked.
// Called by TraceRouteBackward::traceBackwardPath() and backward_dst_deadends_regression().

// Log the backward trace Tile, DST and target coordinates.
// Called by TraceRouteBackward::traceBackwardPath().
void TraceRouteBackward::debug_trace(std::ostream *out, fpga::Tile &tile,
                                     int dst, fpga::Coord source_hint)
{
    if (out)
        *out << "BACKWARD_TRACE tile=(" << tile.coord.x << ',' << tile.coord.y
             << ") dst=" << dst << " aim=(" << source_hint.x << ','
             << source_hint.y << ")\n";
}

// Log the result of probing a candidate Takeoff SRC.
// Called by TraceRouteBackward::traceBackwardPath().
void TraceRouteBackward::debug_probe(std::ostream *out, fpga::Tile &tile,
                                     int src, bool accepted)
{
    if (out)
        *out << "BACKWARD_TRACE_PROBE tile=(" << tile.coord.x << ','
             << tile.coord.y << ") src=" << src << " accepted=" << accepted
             << '\n';
}

// Report the exact DST where the branch reached the current depth limit.
// Called by TraceRouteBackward::traceBackwardPath().
void TraceRouteBackward::debug_depth_limit(std::ostream *out, fpga::Tile &tile,
                                           int dst, size_t depth)
{
    if (out)
        *out << "BACKWARD_TRACE_DEPTH_LIMIT tile=(" << tile.coord.x << ','
             << tile.coord.y << ") dst=" << dst << " depth=" << depth << '\n';
}

// Preserve the deepest failed route suffix without affecting search.
// Called by TraceRouteBackward::traceBackwardPath().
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
// Called by TraceRouteBackward::traceBackwardPath() and TraceRouteBackward::tryBlockedTakeoff().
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

static bool outsideNarrowHeldCorridor(const RouteOvershoot &overshoot,
                                      const RoutePlacementBounds *placement_bounds,
                                      fpga::Coord source_hint, fpga::Coord tile)
{
    return placement_bounds && overshoot.held_sink && overshoot.tiles < held_route_overshoot_tiles &&
        jumpOvershootsTarget(*overshoot.held_sink, tile, source_hint, held_route_overshoot_tiles);
}
// Keep the ordinary held relocation pass in the original driver-to-sink corridor.
// Called by TraceRouteBackward::traceBackwardPath() and TraceRouteBackward::tryBlockedTakeoff().

void TraceRouteBackward::HopLeases::release()
{
    if (!leased)
        return;
    for (size_t i = 0; i < count; ++i)
        bits[i].mask->clearBit(bits[i].node);
    leased = false;
}
// Release the temporary occupancy of one backward hop.
// Called by the hop destructor and TracePathLeases.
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
// Resume a rejected hop if nested routing left its temporary nodes free.
// Called by TracePathLeases on return from a rejected candidate.
// The acquired bits can belong to different occupancy masks.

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
// Offer the reached Takeoff once and keep fixed placement information after refusal.
// Called by traceBackwardPath() and tryBlockedTakeoff().

// A fixed retrace can probe only the routing Tiles that expose the chosen driver.
// Called by TraceRouteBackward::traceBackwardPath() and tryBlockedTakeoff() before pausing for placement.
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
// Called by traceBackwardPath() and tryBlockedTakeoff() for free and occupied Takeoffs.
static bool takeoffFits(const BackwardTakeoffChoice &takeoff, LocalSearchDepth depth)
{
    return depth.allows(takeoff.local_edges.empty()
        ? size_t(takeoff.joint >= 0) + size_t(takeoff.joint2 >= 0)
        : takeoff.local_edges.size() - 1);
}

// Try each occupied Takeoff that fits the remaining depth of this route.
// Called by TraceRouteBackward::traceBackwardPath() before and after trying a predecessor.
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
        const auto try_occupied_slot = [&]()
        {
            BackwardTakeoffChoice takeoff;
            {
                const RouteSearchBudget::Pause pause{probe_parent_budget};
                if ((!known_source && !docking->canPlaceIn(tile)) ||
                    !docking->blocked_driver_probe(tile, source->src, arrival_tile,
                                                  arrival_dst, takeoff) || !takeoffFits(takeoff, depth))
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
        // Offer this occupied Takeoff once before advancing the incoming JUMP.
        // Called by tryBlockedTakeoff() for each eligible source.
        return try_occupied_slot();
    };
    // Test a single source without restarting the incoming search.
    // Called for the known source or by visitIncomingJumpsByAngle().
    if (known_source)
        return !stopped() && try_source(*known_source, CrossbarTransit::direct);
    return visitIncomingJumpsByAngle(incomingJumps(index, arrival_tile, arrival_dst),
                              source_hint - arrival_tile.coord, try_source, stopped);
}
// Check an occupied Takeoff at a packable driver within the active relocation corridor.
// Called by TraceRouteBackward::traceBackwardPath().

// Check whether the trace has reached the five-Tile direction switch distance.
// Called by TraceRouteBackward::traceBackwardPath().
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
    if (accept_route)
        accept_prefix = [&](std::span<const fpga::Wire> prefix)
        {
            std::vector<fpga::Wire> route(prefix.begin(), prefix.end());
            route.insert(route.end(), reverse_edges.rbegin(), reverse_edges.rend());
            route.insert(route.end(), ingress.suffix.begin(), ingress.suffix.end());
            return (*accept_route)(route);
        };
    // Compare the complete candidate, including its Landing and Takeoff.
    // Called by fastSearchToTakeoffAnchor() at its exact reverse DST.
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
            const BackwardTakeoffCancel stop_join = [&]
            {
                return (trace_leases && !trace_leases->available) || docking->searchStopped();
            };
            // Stop the Forward approach when a rejected candidate changed its Backward suffix.
            // Called by the free and occupied Takeoff searches.
            const bool joined = nearby
                ? fastSearchToTakeoffAnchor(*driver.tile, driver.output_locals, anchor, dst,
                    result.fragments, remaining, &stop_join, preempt, accept_prefix,
                    &index, overshoot, takeoff_hops, finish_prefix, hop_cutoff)
                : fastSearchToDirectTakeoffAnchor(*driver.tile, driver.output_locals, anchor, dst,
                    result.fragments, remaining, &stop_join, accept_prefix, index, overshoot, finish_prefix);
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
        // Charge each exact Takeoff to the backward root and any shared held-endpoint allowance.
        // Called for the free and occupied approaches in tryForwardJoin().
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
// Join an exact reverse DST within the approach allowance and remaining root hops.
// Called by TraceRouteBackward::traceBackwardPath() at the direction switch and while checking direct predecessors.
// A fixed endpoint can expose different output LOCALs on several routing Tiles.

bool TraceRouteBackward::RetainedBounds::narrow(fpga::Coord reached, fpga::Coord sink,
                                               int overshoot_tiles)
{
    const auto axis = [overshoot_tiles](int reached, int sink, int &lowest, int &highest)
    {
        if (reached > sink + overshoot_tiles)
            lowest = std::max(lowest, reached - overshoot_tiles);
        else if (reached < sink - overshoot_tiles)
            highest = std::min(highest, reached + overshoot_tiles);
        return lowest <= highest;
    };
    // Limit one coordinate to anchors whose forward corridor includes the reached Tile.
    // Called for each axis by RetainedBounds::narrow().
    return axis(reached.x, sink.x, lowest.x, highest.x) &&
           axis(reached.y, sink.y, lowest.y, highest.y);
}
// Narrow the retained origins to those that can include the predecessor within the current overshoot.
// Called before TraceRouteBackward::traceBackwardPath() opens a retained predecessor's Crossbar.

bool TraceRouteBackward::RetainedBounds::contains(fpga::Coord anchor) const
{
    return lowest.x <= anchor.x && anchor.x <= highest.x &&
           lowest.y <= anchor.y && anchor.y <= highest.y;
}
// Check whether the exact retained origin can supply the complete suffix within the allowed corridor.
// Called by TraceRouteBackward::traceBackwardPath() before accepting the retained route.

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
// Recognize a forward JUMP that crosses the fixed input and goes too far on the other side.
// Called by TraceRouteBackward::traceBackwardPath() during Moving Trunks, including the unplaced driver search.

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
    visitDestinationsByAngle(*tile.cb_type, nullptr, source_hint - tile.coord, free_arrivals, [&](int dst)
    {
        return visitIncomingJumpsByAngle(TraceRouteBackward::incomingJumps(index, tile, dst), source_hint - tile.coord,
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
    // Compare live incoming JUMPs that lead into one free direct predecessor.
    // Called for each free direct DST by preferredRetainedPredecessor().
    // Each JUMP has a different physical origin, distance and lease.
    return preferred;
}
// Pick a direct retained DST or order a free approach using live occupancy and active path marks.
// Called by TraceRouteBackward::traceBackwardPath() for remote retained Landing with hops left.
// A DST can have multiple resolved incoming JUMPs whose locations and leases vary independently.

std::vector<fpga::Wire> BackwardArrival::suffix() const
{
    std::vector<fpga::Wire> path;
    TraceRouteBackward::writeSuffix(path, reverse_edges, ingress);
    markGraphArrivals(path);
    return path;
}
// Write the active reverse edges and Landing in driver-to-sink order.
// Called by reverseFastSearchToAnchor() and routeBackwardToTakeoff().

bool TraceRouteBackward::traceBackwardPath(fpga::Tile &arrival_tile, int arrival_dst,
                                           fpga::Coord source_hint,
                                           BackwardResolveIndex &index,
                                           std::ostream *decisions,
                                           BackwardTakeoffRoute &result, bool &stopped,
                                           const TerminalIngress &ingress, size_t depth,
                                           bool entering_tile, RouteSearchBudget *root_budget, size_t &remaining_expansions,
                                           size_t depth_limit, size_t root_hop_limit, bool &cutoff, size_t *takeoff_work_left,
                                           const RetainedBounds *retained_bounds,
                                           const RoutePlacementBounds *placement_bounds,
                                           size_t nearby_takeoff_limit,
                                           BackwardTakeoffStateView *path_states, bool retained_branch_has_work_share,
                                           BridgeTakeoffWork *bridge_work, BackwardRouteDepth *route_depth,
                                           const TracePathLeases *trace_leases, const BackwardEndpoint *endpoint)
{
    if (!routeSearchHasStackRoom())
        return false;
    auto *entered_tile = entering_tile ? &arrival_tile : nullptr;
    std::optional<RouteTileVisit> visit(std::in_place, entered_tile);
    if (!visit->accepted)
    {
        ++result.tile_visit_reject_count;
        return false;
    }

    const auto leave = [&] { visit.reset(); };
    const auto reenter = [&]
    {
        visit.emplace(entered_tile);
        return visit->accepted;
    };
    // Restore the physical Tile visit only while the backward frame is active.
    // Called by TracePathLeases when a real driver candidate returns.
    const TracePathLeases visited{trace_leases, leave, reenter};
    if (trace_leases)
        trace_leases = &visited;

    const bool fixed_takeoffs_only = !fixed_driver_tiles.empty() && !docking->hasDriver() &&
        !docking->blocked_driver_probe && !docking->placement_allowed;
    // With no placement work, poll stage cancellation at the same interval as enterExpansion().
    const bool poll_stage = !fixed_takeoffs_only || depth == 0 || (result.expanded & 15u) == 0;
    stopped = remaining_expansions == 0 || (poll_stage && docking->searchStopped());
    if (endpoint && !stopped && !InputRepairBudget::expand())
        stopped = result.expansion_limit_reached = true;
    if (stopped || !RouteSearchBudget::enterExpansion(root_budget, depth == 0, result.expanded))
    {
        result.expansion_limit_reached |= remaining_expansions == 0;
        retain_failure(result, arrival_tile, arrival_dst, reverse_edges,
                       ingress);
        return true;
    }

    --remaining_expansions;
    result.free_terminal_ingress = true;
    ++result.expanded;
    countRouteSearchExpansion(engine);
    debug_trace(decisions, arrival_tile, arrival_dst, source_hint);
    const BackwardArrival arrival{&arrival_tile, arrival_dst, depth, reverse_edges, ingress};
    if (endpoint)
    {
        const auto action = endpoint->enter(arrival);
        if (action != SearchStep::expand)
            return action == SearchStep::done;
    }

    if (retained_anchors)
    {
        const auto anchor = retained_anchors->find({&arrival_tile, arrival_dst});
        if (anchor != retained_anchors->end())
        {
            if (!retained_bounds->contains(arrival_tile.coord))
                return false;
            writeSuffix(result.fragments, reverse_edges, ingress);
            auto &first = result.fragments.front();
            if (first.type == fpga::Wire::WIRE_CROSSBAR)
            {
                first.pos = route_detail::ROUTE_POS_FORK;
                first.owns_dst = false;
            }
            else
                first.owns_from = false;
            markGraphArrivals(result.fragments);
            if (accept_route && !(*accept_route)(result.fragments))
            {
                result.fragments.clear();
                return false;
            }
            if (accept_retained_candidate)
            {
                const RouteSearchBudget::Pause pause{root_budget};
                const auto finish = [&]
                {
                    const bool accepted = (*accept_retained_candidate)(anchor->second, result.fragments);
                    if (!accepted && trace_leases && path_states)
                        for (auto &[tile, state] : *path_states)
                            state = tile->cb;
                    return accepted;
                };
                // Finish a reached retained Takeoff and refresh projected occupancy after rejection.
                // Called by this retained frame and by TracePathLeases for a joined driver.
                if (!(trace_leases ? trace_leases->withLiveLeases(finish) : finish()))
                {
                    result.fragments.clear();
                    return false;
                }
            }
            result.anchor_id = anchor->second;
            result.source_tile = &arrival_tile;
            result.completed_from_anchor = result.success = true;
            return true;
        }
    }
    // The backward suffix and its forward Takeoff share the root STEP.
    const size_t takeoff_hops = depth_limit - depth;
    const bool nearby_fixed_driver = nearFixedDriver(arrival_tile);
    if (route_depth && !route_depth->within_driver_hops(arrival_tile, takeoff_hops))
    {
        cutoff = true;
        return false;
    }
    if (route_depth && takeoff_hops && !nearby_fixed_driver)
    {
        const auto incoming = resolveBackwardSources(index, {arrival_tile.coord.x, arrival_tile.coord.y,
                                                             arrival_dst}, true);
        if (incoming && !incoming->empty() &&
            std::ranges::none_of(*incoming, [&](const BackwardResolveSource &source)
            {
                return source.tile && route_depth->within_driver_hops(*source.tile, takeoff_hops - 1);
            }))
        {
            cutoff = true;
            return false;
        }
    }
    if (nearby_fixed_driver)
    {
        const bool bridge_has_work = !bridge_work || bridge_work->free ||
            (docking->fixed_takeoff_preemption && bridge_work->occupied);
        const bool can_join = bridge_has_work &&
            (!takeoff_work_left || *takeoff_work_left != 0) &&
            std::ranges::any_of(fixed_driver_tiles, [&](const auto &driver)
        {
            return driver.tile && withinSearchWindow(arrival_tile.coord, driver.tile->coord,
                         fpga::ROUTE_DIRECTION_SWITCH_DISTANCE) &&
                   mayFeedTakeoffAnchor(*driver.tile, arrival_tile, arrival_dst, index,
                                        root_budget, !docking->fixed_takeoff_preemption, overshoot);
        });
        if (can_join && !takeoff_hops)
        {
            cutoff |= depth_limit < root_hop_limit;
            return false;
        }
        if (can_join && !RouteSearchBudget::expired(root_budget) &&
            tryForwardJoin(arrival_tile, arrival_dst, result, ingress, remaining_expansions,
                           takeoff_work_left, root_budget, index, nearby_takeoff_limit, takeoff_hops,
                           bridge_work, trace_leases, depth_limit < root_hop_limit ? &cutoff : nullptr))
            return true;
        if (remaining_expansions == 0 || docking->searchStopped())
        {
            stopped = true;
            result.expansion_limit_reached = remaining_expansions == 0;
            retain_failure(result, arrival_tile, arrival_dst, reverse_edges, ingress);
            return true;
        }
        return false;
    }

    if (depth >= depth_limit)
    {
        cutoff = true;
        debug_depth_limit(decisions, arrival_tile, arrival_dst, depth);
        retain_failure(result, arrival_tile, arrival_dst, reverse_edges, ingress);
        return false;
    }

    RouteSearchBudget::NodeProbeTimer probe_timer;
    const auto search_stopped = [&]
    {
        return stopped || (trace_leases && !trace_leases->available) ||
               probe_timer.expired(root_budget);
    };
    const fpga::Coord destination = fixed_driver_position.value_or(source_hint);
    // A typed Landing ingress can start away from the held sink Crossbar.
    const fpga::Coord route_origin = overshoot.held_sink.value_or(ingress.tile->coord);
    RouteOvershoot transit_overshoot = overshoot;
    transit_overshoot.held_sink.reset();
    RouteSearchBudget *probe_parent_budget =
        engine == RouteSearchEngine::moving_trunk ? root_budget : nullptr;
    bool checked_direct_takeoff = false;
    const auto follow = [&](const BackwardResolveSource &candidate, CrossbarTransit transit)
    {
        const auto *source = &candidate;
        if (endpoint && !endpoint->admit(arrival, candidate))
            return false;
        // Endpoint probes already counted the incoming JUMP before transit.
        if (!endpoint && transit == CrossbarTransit::direct)
            ++result.incoming_edges;
        auto &tile = *source->tile;
        if (outsideNarrowHeldCorridor(overshoot, placement_bounds, source_hint, tile.coord))
            return false;
        // A sparse endpoint view borrows live leases for Tiles without overrides.
        auto &state = path_states && (!endpoint || path_states->contains(&tile))
            ? path_states->try_emplace(&tile, tile.cb).first->second : tile.cb;
        if (retained_anchors && decisions)
            *decisions << "RETAINED_BACKWARD_SRC tile=(" << tile.coord.x << ',' << tile.coord.y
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
        fpga::Coord predecessor_hint = source_hint;
        if (retained_bounds)
        {
            predecessor_bounds = *retained_bounds;
            const auto reaches_origin = [&](RetainedBounds &bounds, int allowance)
            {
                return !jumpOvershootsTarget(tile.coord, arrival_tile.coord, ingress.tile->coord, allowance) &&
                       bounds.narrow(tile.coord, ingress.tile->coord, allowance);
            };
            // Check the new JUMP and its remaining retained origins under one overshoot bound.
            // Called for the active corridor and an eligible retry in traceBackwardPath().
            if (!reaches_origin(predecessor_bounds, overshoot.tiles))
            {
                if (overshoot.wider_anchor_seen && !*overshoot.wider_anchor_seen &&
                    !state.src_busy.nodes.testBit(source->src))
                {
                    auto wider_bounds = *retained_bounds;
                    *overshoot.wider_anchor_seen = reaches_origin(wider_bounds, held_route_overshoot_tiles);
                }
                if (decisions)
                    *decisions << "RETAINED_BACKWARD_OVERSHOOT tile=(" << tile.coord.x << ','
                               << tile.coord.y << ") src=" << source->src << '\n';
                return false;
            }

            if (!predecessor_bounds.contains(source_hint))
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
                if (decisions)
                    *decisions << "RETAINED_BACKWARD_HEADING tile=(" << tile.coord.x << ','
                               << tile.coord.y << ") aim=(" << predecessor_hint.x << ','
                               << predecessor_hint.y << ")\n";
            }
        }
        if (&tile != &arrival_tile && !RouteTileVisit::available(&tile))
        {
            ++result.tile_visit_reject_count;
            return false;
        }

        RoutePlacementBounds predecessor_placement;
        if (placement_bounds)
        {
            predecessor_placement = *placement_bounds;
            if (!predecessor_placement.narrow(ingress.tile->coord, arrival_tile.coord,
                                              tile.coord, transit_overshoot.tiles))
                return false;
        }

        const bool direct = transit == CrossbarTransit::direct;
        const bool src_busy = state.src_busy.nodes.testBit(source->src);
        const bool marked = arrival_tile.cb.dst_deadend.nodes.testBit(arrival_dst);
        if (!direct && (src_busy || (marked && !retained_anchors)))
            return false;

        bool placement_allowed = false;
        if (!endpoint && direct && !fixed_takeoffs_only &&
            (!src_busy || docking->blocked_driver_probe || result.blocked_reverse_cut.empty()))
        {
            // Charge bounds checks to the trace. Only a Moving placement
            // callback can suspend the parent timer inside canPlaceIn().
            placement_allowed = (!placement_bounds || predecessor_placement.contains(tile.coord)) &&
                                mayProbeDriverTile(*this, tile) &&
                                docking->canPlaceIn(tile, probe_parent_budget);
        }

        if (src_busy)
        {
            if (placement_allowed)
            {
                if (tryBlockedTakeoff(arrival_tile, arrival_dst, source_hint,
                                      index, result, ingress, probe_parent_budget, nullptr, source, trace_leases,
                                      {depth_limit - depth, &cutoff}))
                    return true;
                docking->recordBackwardSourceBlock(result, tile,
                                                   source->src);
            }

            return false;
        }

        if (!checked_direct_takeoff && direct &&
            std::ranges::any_of(fixed_driver_tiles, [&](const auto &driver) { return driver.tile == &tile; }))
        {
            checked_direct_takeoff = true;
            if (tryForwardJoin(arrival_tile, arrival_dst, result, ingress, remaining_expansions,
                               takeoff_work_left, root_budget, index, nearby_takeoff_limit, takeoff_hops, nullptr, trace_leases))
                return true;
            if (remaining_expansions == 0 || docking->searchStopped())
            {
                stopped = true;
                result.expansion_limit_reached = remaining_expansions == 0;
                retain_failure(result, arrival_tile, arrival_dst, reverse_edges, ingress);
                return true;
            }
        }

        if (direct && marked && !placement_allowed && !retained_anchors)
        {
            ++result.failure_cache_hits;
            return false;
        }

        const auto try_free_slot = [&]()
        {
            BackwardTakeoffChoice takeoff;
            bool accepted = false;
            if (placement_allowed)
            {
                ++result.probe_calls;
                {
                    const RouteSearchBudget::Pause pause{probe_parent_budget};
                    accepted = docking->tryDriver(tile, source->src, takeoff);
                }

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
                takeoffFits(takeoff, {depth_limit - depth - 1, &cutoff}) &&
                canUsePhysicalJump(state, takeoff.local, source->src,
                                   takeoff.joint, takeoff.joint2, true))
            {
                writeSuffix(result.fragments, reverse_edges, ingress);
                prependTakeoff(result.fragments, {arrival_tile, arrival_dst, *source}, takeoff);
                result.source_tile = &tile;
                result.source_src = source->src;
                result.takeoff = takeoff;
                if (acceptReachedDriver(result, probe_parent_budget, trace_leases))
                {
                    result.success = true;
                    return true;
                }
                result.fragments.clear();
            }
            return false;
        };
        // Complete one free Takeoff with the current reverse path held on the stack.
        // Called by backward traceBackwardPath() once per eligible incoming SRC.
        if (placement_allowed && try_free_slot())
            return true;
        if (search_stopped())
            return false;

        if (placement_allowed &&
            tryBlockedTakeoff(arrival_tile, arrival_dst, source_hint,
                              index, result, ingress, probe_parent_budget, nullptr, source, trace_leases,
                              {depth_limit - depth, &cutoff}))
            return true;

        if (marked && !retained_anchors)
            return false;

        const auto *masks = reverseMasks(index, *tile.cb_type);
        if (!masks)
            return false;
        const auto &direct_arrivals = masks->source_dsts.get(source->src).nodes;
        // The exact final JUMP was already offered to the endpoint probe.
        // A transit predecessor still needs one more JUMP from the departure Tile.
        const auto *departure = endpoint ? endpoint->departure : nullptr;
        if (departure && depth + 1 == depth_limit)
        {
            cutoff |= tile.cb_type->dsts_reaching_src.get(source->src).nodes != NodeMask{} ||
                      masks->source_joints.get(source->src).nodes != NodeMask{};
            return false;
        }
        if (retained_anchors && depth + 1 == depth_limit && fixed_driver_tiles.empty() &&
            !docking->hasDriver() && !docking->blocked_driver_probe)
        {
            const auto first = retained_anchors->lower_bound({&tile, 0});
            if (first == retained_anchors->end() || first->first.first != &tile)
            {
                // A deeper pass can use this Tile for transit.
                cutoff |= direct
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
            if (path_states)
                blocked_locals |= state.local_busy.nodes;
        }
        // Alternate LOCAL/JOINT chains to one DST share the work for that Takeoff.
        const bool share_bridge_work = transit == CrossbarTransit::bridged &&
            fixed_driver_tiles.size() == 1 && nearFixedDriver(tile);
        int bridge_dst = -1;
        BridgeTakeoffWork approach_work{0, 0};
        const bool remote_retained = direct && retained_anchors &&
            !withinSearchWindow(ingress.tile->coord, predecessor_hint, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
        auto untried_direct_arrivals = remote_retained
            ? direct_arrivals & ~state.dst_busy.nodes : NodeMask{};
        const auto visit_predecessor = [&](int dst, const CrossbarPath *path)
        {
            const size_t next_depth = depth + 1 + (path ? path->depth : 0);
            if (departure && next_depth + 1 >= depth_limit)
            {
                if (next_depth == depth_limit)
                {
                    cutoff = true;
                    return false;
                }
                const auto *directions = backwardDirections(index, tile);
                if (directions && !directions->get(fpga::CBType::hopDirectionIndex(
                            departure->coord - tile.coord)).nodes.testBit(dst))
                {
                    cutoff = true;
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
            if (retained_anchors && decisions)
                *decisions << "RETAINED_BACKWARD_PREDECESSOR dst=" << dst
                           << " busy=" << occupied_dst << " retained=" << retained_dst << '\n';
            // Both anchor checks may invoke the Moving packing callback.
            if (!endpoint && occupied_dst && !retained_dst && !docking->blocked_driver_probe)
            {
                if (!fixed_takeoffs_only && result.blocked_reverse_cut.empty())
                {
                    const RouteSearchBudget::Pause pause{probe_parent_budget};
                    docking->recordBackwardDstBlock(result, tile, dst, index);
                }
                return false;
            }
            if (!endpoint && !retained_anchors && tile.cb.dst_deadend.nodes.testBit(dst) &&
                !nearFixedDriver(tile))
            {
                const RouteSearchBudget::Pause pause{fixed_takeoffs_only ? nullptr : probe_parent_budget};
                if (fixed_takeoffs_only || !docking->canPlaceAtReverseAnchor(tile, dst, index))
                {
                    ++result.failure_cache_hits;
                    return false;
                }
            }

            if (!endpoint && next_depth == depth_limit && !occupied_dst && !retained_dst)
            {
                // Both fixed and movable outputs need one more JUMP to reach this DST.
                // An existing branch can join here without another JUMP.
                cutoff = true;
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
                // The preceding fragment identifies the next node toward the sink.
                // Called for typed reverse transit and recursively for each bridge.
                write_arcs(write_arcs, path);
                appendRouteEdge(reverse_edges, tile.coord, fpga::CB_NODE_DST, dst, tile.coord,
                    path->bridge.type, path->bridge.node);
            }

            if (endpoint)
            {
                const BackwardArrival predecessor{&tile, dst, next_depth, reverse_edges, ingress};
                const auto action = endpoint->predecessor(predecessor, occupied_dst);
                if (action != SearchStep::expand || occupied_dst)
                    return action == SearchStep::done;
            }
            untried_direct_arrivals.clearBit(dst);
            const size_t hops_left = depth_limit - next_depth + 1;
            // Reserve work for later predecessors on large branches. Once the active branch
            // has only one short trace left, let deeper forks spend it without subdividing again.
            const bool share_retained_work =
                (!retained_branch_has_work_share || remaining_expansions > route_detail::fixed_trace_budget) &&
                remote_retained && !retained_dst && hops_left > 1 &&
                untried_direct_arrivals != NodeMask{} && remaining_expansions > hops_left;
            const size_t branch_allowance = share_retained_work
                ? std::max(hops_left, remaining_expansions / 2) : 0;
            size_t branch_work = branch_allowance;
            bool branch_stopped = false;
            const auto advance = [&](const TracePathLeases *leases)
            {
                return occupied_dst && !retained_dst
                    ? tryBlockedTakeoff(tile, dst, source_hint, index, result, ingress,
                                        probe_parent_budget,
                                        placement_bounds ? &predecessor_placement : nullptr,
                                        nullptr, leases, {depth_limit - next_depth, &cutoff})
                    : traceBackwardPath(tile, dst, predecessor_hint, index, decisions, result,
                           share_retained_work ? branch_stopped : stopped,
                           ingress, next_depth, &tile != &arrival_tile, root_budget,
                           share_retained_work ? branch_work : remaining_expansions,
                           depth_limit, root_hop_limit, cutoff, takeoff_work_left,
                           retained_bounds ? &predecessor_bounds : nullptr,
                           placement_bounds ? &predecessor_placement : nullptr,
                           nearby_takeoff_limit, path_states,
                           retained_branch_has_work_share || share_retained_work,
                           share_bridge_work ? &approach_work : nullptr, route_depth, leases, endpoint);
            };
            // Enter the next physical Tile and pass its temporary lease chain.
            // Called for direct and bridged backward transit.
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
            // Keep each typed bridge lease in its recursive frame and suspend it for a real move.
            // Called by visit_predecessor() and recursively for each bridge node.
            const auto release = [&] { leases.release(); };
            const auto reacquire = [&] { return leases.reacquire(); };
            const TracePathLeases scope{trace_leases, release, reacquire};
            const bool joined_branch = trace_leases ? follow_bridge(follow_bridge, path, &scope)
                : withTransitLeases(state, path, [&] { return advance(nullptr); });
            bool exhausted_share = false;
            if (share_retained_work)
            {
                remaining_expansions -= branch_allowance - branch_work;
                exhausted_share = branch_stopped && branch_work == 0 && !docking->searchStopped();
                stopped = branch_stopped && !exhausted_share;
                if (exhausted_share)
                    result.expansion_limit_reached = false;
            }
            return joined_branch && !exhausted_share;
        };
        // Test a predecessor and restore its temporary path and leases on every return.
        // Called by searchBackwardCrossbar() for the preferred approach and by visitBridgedDestination() for transit.

        const int preferred = remote_retained && depth + 1 < depth_limit
            ? preferredRetainedPredecessor(tile, direct_arrivals, untried_direct_arrivals,
                *retained_anchors, predecessor_hint, ingress.tile->coord, overshoot.tiles, index,
                search_stopped, path_states)
            : -1;
        if (preferred >= 0 && decisions && !search_stopped())
            *decisions << "RETAINED_BACKWARD_PREFERRED tile=(" << tile.coord.x << ',' << tile.coord.y
                       << ") dst=" << preferred << '\n';
        const bool check_local_paths = endpoint && transit == CrossbarTransit::bridged &&
            (masks->source_locals.get(source->src).nodes != NodeMask{} ||
             masks->source_joints.get(source->src).nodes != NodeMask{});
        if (check_local_paths)
            blocked_locals = ~NodeMask{};
        if (searchBackwardCrossbar({&tile, fpga::CB_NODE_SRC, source->src}, *masks,
            backwardDirections(index, tile), predecessor_hint - tile.coord, preferred,
            blocked_locals, blocked_joints, visit_predecessor, search_stopped, transit,
            {depth_limit - depth - 1, &cutoff}, index, root_budget))
            return true;
        if (!check_local_paths || !root_budget)
            return false;
        const auto stopped_local = [&] { return search_stopped() || docking->searchStopped(); };
        const auto exhausted_joint = [&](int joint)
        {
            if (&state == &tile.cb)
                markJointDstDeadend(tile, joint, &index, root_budget);
        };
        // Verify deadends across dedicated links only for the live Crossbar.
        // Called by visitTakeoffPathsViaLocal() after exhausting a JOINT.
        return visitTakeoffPathsViaLocal(tile, source->src, state, *masks,
            blockedTransitLocals(tile, &state) | tile.pin_state.leased_nodes,
            fpga::packedInputJointReservations(tile), *root_budget, stopped_local,
            exhausted_joint, visit_predecessor, {depth_limit - depth - 1, &cutoff});
    };
    // Check placement and enter visitBridgedDestination with the predecessor's heading and active leases.
    // Called synchronously by visitIncomingJumpsByAngle() for each source and transit phase.
    const auto incoming = incomingJumps(index, arrival_tile, arrival_dst);
    if (endpoint)
    {
        // Test all possible terminal connections before extending the suffix.
        const auto probe = [&](const BackwardResolveSource &source, CrossbarTransit)
        {
            return endpoint->admit(arrival, source) && endpoint->probe(arrival, source);
        };
        if (visitIncomingJumpsByAngle(incoming, source_hint - arrival_tile.coord, probe, search_stopped))
            return true;
        if (arrival_tile.cb.dst_deadend.nodes.testBit(arrival_dst))
        {
            ++result.failure_cache_hits;
            return false;
        }
    }
    if (visitIncomingJumpsByAngle(incoming,
                           source_hint - arrival_tile.coord, follow, search_stopped, CrossbarTransit::all))
        return true;

    if (endpoint)
        return false;
    if (!retained_anchors && !search_stopped() && markDeadend(arrival_tile, arrival_dst, index))
        ++result.failed_states;
    retain_failure(result, arrival_tile, arrival_dst, reverse_edges, ingress);
    return false;
}
// Search incoming JUMPs and their bridges once per root depth pass.
// Called by IngressVisitor::operator(), traceFromLanding() and recursively by traceBackwardPath().

bool TraceRouteBackward::IngressVisitor::operator()(
    const BackwardTerminalIngress &ingress, size_t *shared_ingress_work) const
{
    auto *moving_work = trace.moving_work_left;
    if (moving_work && *moving_work == 0)
    {
        stopped = result.expansion_limit_reached = true;
        return true;
    }
    trace.reverse_edges.clear();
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
    const size_t landing_depth = route_detail::routeSearchDepth(ingress.suffix);
    // An external Landing has already spent part of the root STEP getting to this DST.
    // Its distance to the driver cannot bound the portion already traced from the pin.
    const size_t depth_limit = std::min(hop_limit, route_depth ? route_depth->limit : 10 * step);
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
    const auto trace_ingress = [&](size_t hops, size_t &work_remaining, bool &pass_cutoff)
    {
        // An open driver trace still needs a JUMP from its SRC to this DST.
        // A retained branch may end at the DST itself.
        const bool open_takeoff = !trace.fixed_driver_position && trace.fixed_driver_tiles.empty() &&
            !trace.retained_anchors;
        if (landing_depth > hops || (open_takeoff && landing_depth == hops))
        {
            pass_cutoff = true;
            return false;
        }
        auto *distance_bound = route_depth && !ingress.suffix.empty() &&
            ingress.suffix.back().from != ingress.tile->coord ? route_depth : nullptr;
        return trace.traceBackwardPath(*ingress.tile, ingress.dst, source_hint, index, decisions,
                          result, stopped, ingress, 0,
                          RouteTileVisit::visits(*ingress.tile) == 0,
                          route_depth ? route_depth->budget : &budget,
                          work_remaining, hops - landing_depth, depth_limit - landing_depth, pass_cutoff, takeoff_work_left,
                          trace.retained_anchors ? &retained_bounds : nullptr,
                          scan_placements ? &all_placements : nullptr, nearby_takeoff_limit,
                          path_states, false, nullptr, distance_bound, ingress.trace_leases);
    };
    // Start a bounded pass from the same Landing ingress with the same root timer.
    // Called by IngressVisitor::operator() for shallow passes and deeper Landing and placement traces.
    const size_t initial_depth = trace.docking->initial_moving_depth;
    bool joined = false;
    if (route_depth)
    {
        joined = trace_ingress(depth_limit, remaining_expansions, cutoff);
        route_depth->cutoff |= !joined && cutoff && depth_limit < hop_limit;
    }
    else
    {
        // Try other arrivals at the current depth before following a long detour.
        const auto try_depth = [&](size_t hops, bool &pass_cutoff)
        {
            return trace_ingress(hops, remaining_expansions, pass_cutoff);
        };
        // Search one backward depth with the root timer and remaining states.
        // Called by iterativeFastSearch() for each reached depth boundary.
        const auto stop_depths = [&]
        {
            return stopped || RouteSearchBudget::expired(&budget);
        };
        // Stop reopening the ingress after the root allowance expires.
        // Called by iterativeFastSearch() between all backward passes.
        const bool distant_heading = !withinSearchWindow(ingress.tile->coord, destination,
                                                           fpga::ROUTE_DIRECTION_SWITCH_DISTANCE);
        if (scan_placements && (prefer_shallow_placement || ingress_limit > route_detail::fixed_trace_budget))
        {
            // The nearest nonlocal driver can be one Tile away. Its first STEP
            // includes a direct departure and a turn toward a held input.
            joined = route_detail::searchPlacementByStep(ingress.tile->coord, destination, depth_limit,
                                                         try_depth, stop_depths, initial_depth,
                                                         prefer_shallow_placement ? 1 : 2);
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
                joined = iterativeFastSearch(ingress.tile->coord, destination, depth_limit,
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
// Step backward depth toward the driver or retained branch, starting deeper on a Moving retry.
// Passed by TraceRouteBackward::run() to RouteEndpoints::visitLeasedIngress() and RouteEndpoints::visitBackwardTerminals().

// Establish one driver or retained-branch trace with the sink's packing reservations.
// Called by traceBackwardToTakeoff() and the placed Landing and Takeoff proofs in traceMovingConnection().
BackwardTakeoffRoute TraceRouteBackward::run(fpga::Tile &target, NodeMask pins,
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
    const bool search_by_length = fixed_driver_position && !landing && !retained_anchors &&
        hasExternalLanding(*docking, target, pins, reserved_terminal_joints, index);
    const auto *caller_accept = accept_route;
    auto *caller_work = moving_work_left;
    const size_t initial_work = caller_work ? std::min(*caller_work, max_expansions) : max_expansions;
    const size_t step = search_by_length ? fastSearchStep(target.coord, *fixed_driver_position) : 0;
    RouteSearchBudget depth_budget{"fastSearchBackwardFixedDriver", initial_work};
    auto &depth_work = depth_budget.states_left;
    absl::flat_hash_map<std::pair<const fpga::Tile *, int>, size_t> step_ingress_work;
    absl::flat_hash_map<const fpga::Tile *, size_t> tile_distances;
    std::deque<std::pair<const fpga::Tile *, size_t>> pending_tiles;
    size_t distance_work = std::min(initial_work, nearby_takeoff_limit);
    if (search_by_length && index.device)
        for (const auto &driver : fixed_driver_tiles)
            if (driver.tile && tile_distances.try_emplace(driver.tile, 0).second)
                pending_tiles.emplace_back(driver.tile, 0);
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
            visitForwardTileNeighbors(*index.device, *departure, [&](const fpga::Tile *arrival)
            {
                const size_t distance = previous_hops + 1;
                if (arrival && tile_distances.try_emplace(arrival, distance).second)
                    pending_tiles.emplace_back(arrival, distance);
            });
            // Count each Tile once regardless of its current occupancy.
            // Called by visitForwardTileNeighbors() for each neighbor of the preceding layer.
        }
        const auto known = tile_distances.find(&tile);
        return known != tile_distances.end() && known->second <= hops;
    };
    // Rule out a JUMP search when even the relaxed Tile graph needs more hops.
    // Called by traceBackwardPath() for the last arrival and its possible predecessor Tiles.
    // Expanding successive Tile layers gives a lower bound regardless of which nodes a route leases.
    const auto ingress_has_work = [&](const fpga::Tile &tile, int dst)
    {
        const auto work = step_ingress_work.find({&tile, dst});
        return work == step_ingress_work.end() || work->second != 0;
    };
    // Bypass a repeated external Landing path before leasing it if this STEP spent the DST's allowance.
    // Called by RouteEndpoints::TerminalSearch::enter().
    BackwardRouteDepth depth{.limit = step, .budget = &depth_budget,
                            .ingress_has_work = ingress_has_work,
                            .within_driver_hops = within_driver_hops};
    const TakeoffPathAccept accept_at_depth = [&](std::span<const fpga::Wire> route)
    {
        if (route_detail::routeSearchDepth(route) > depth.limit)
        {
            depth.cutoff = true;
            return false;
        }
        return !caller_accept || (*caller_accept)(route);
    };
    // Check the complete Takeoff, transit and Landing length at the current STEP.
    // Called when the physical trace or its forward Takeoff join has a complete route.
    const on_return restore_search([&]
    {
        if (search_by_length && caller_work)
            *caller_work -= initial_work - depth_work;
        moving_work_left = caller_work;
        accept_route = caller_accept;
    });
    // Restore the caller's accept callback and charge all completed STEP passes to its work allowance.
    // Called when run() returns or unwinds after a timeout.
    if (search_by_length)
    {
        moving_work_left = &depth_work;
        accept_route = &accept_at_depth;
        RouteSearchBudget::enterSearch(&depth_budget);
    }
    size_t landing_expansions = moving_work_left
        ? std::min(max_expansions, *moving_work_left) : max_expansions;
    size_t landing_limit = landing_expansions;
    const auto charge_landing = [&]
    {
        const size_t used = landing_limit - landing_expansions;
        result.expansions_used += used;
        if (moving_work_left)
            *moving_work_left -= used;
    };
    // Account for typed Landing work within the same Moving scan as physical JUMPs.
    // Called before entering a physical ingress and at the end of run().
    // A retained candidate can publish routes while the reverse search keeps its path marks private.
    BackwardTakeoffStateView candidate_path_states;
    auto *path_states = accept_retained_candidate ? &candidate_path_states : nullptr;
    const IngressVisitor visit_ingress{*this, source_hint, index, decisions, result, stopped,
        takeoff_work_left, hop_limit, nearby_takeoff_limit, path_states, prefer_shallow_placement,
        search_by_length ? &depth : nullptr};
    bool ingress_limit_reached = false;
    const auto visit = [&](const BackwardTerminalIngress &ingress)
    {
        charge_landing();
        size_t *ingress_work = nullptr;
        if (search_by_length && ingress.tile != &target)
            ingress_work = &step_ingress_work.try_emplace({ingress.tile, ingress.dst},
                nearby_takeoff_limit).first->second;
        const bool joined = visit_ingress(ingress, ingress_work);
        ingress_limit_reached |= result.expansion_limit_reached;
        if (moving_work_left)
            landing_expansions = std::min(landing_expansions, *moving_work_left);
        landing_limit = landing_expansions;
        return joined;
    };
    // Charge each ingress and remember whether any reverse JUMP search had unfinished work.
    // Called by run() and passed to visitLeasedIngress() and visitBackwardTerminals().
    if (landing && retained_anchors)
    {
        // Keep incumbent leases in place and mark the rest of this compact ingress on the active path.
        HopLeases leases;
        for (const auto &node : landing->nodes)
        {
            auto &state = path_states ? path_states->try_emplace(node.tile, node.tile->cb).first->second : node.tile->cb;
            leases.lease(RouteEndpoints::terminalMask(state, node.type), node.node);
        }
        visit(*landing);
    }
    else if (landing)
        docking->visitLeasedIngress(*landing, target, visit);
    else
    {
        auto landing_bounds = overshoot;
        landing_bounds.held_sink.reset();
        do
        {
            const size_t before = landing_expansions;
            depth.cutoff = false;
            step_ingress_work.clear();
            if (decisions && search_by_length)
                *decisions << "BACKWARD_ROUTE_STEP depth=" << depth.limit << '\n';
            docking->visitBackwardTerminals(target, pins, source_hint, index, decisions,
                                           result, stopped, landing_expansions,
                                           reserved_terminal_joints, visit,
                                           overshoot.bound_local_landing ? &landing_bounds : nullptr,
                                           fixed_driver_position, search_by_length ? &depth : nullptr);
            if (!search_by_length)
                break;
            charge_landing();
            landing_limit = landing_expansions = std::min(max_expansions, depth_work);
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
                visitSearchNodes(*target.cb_type, fpga::CB_NODE_LOCAL, pins, [&](int pin)
                {
                    const auto bound = depth.minimum_depth.find({&target, fpga::CB_NODE_LOCAL, pin});
                    minimum = std::min(minimum, bound == depth.minimum_depth.end() ? 0 : bound->second);
                    return minimum == 0;
                });
                // Each mapped input may have a different lower bound.
                // Called once per pin before deepening the fixed-driver search.
                ++depth.limit;
                if (minimum != std::numeric_limits<size_t>::max())
                    depth.limit = std::max(depth.limit, minimum);
            }
            depth.limit = std::min(depth.limit, hop_limit);
        }
        while (landing_expansions != 0);
    }
    charge_landing();
    if (!result.success)
        result.expansion_limit_reached |= ingress_limit_reached ||
            (moving_work_left && *moving_work_left == 0);
    return result;
}
// Trace in the requested depth order, sharing one root work allowance across fixed-driver STEP passes.
// Called by traceBackwardToTakeoff(), traceMovingConnection(), traceFixedConnection(), and the Backward engine fixtures.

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
    return trace.run(target, pins, source_hint, index, decisions, landing,
                     reserved_terminal_joints, takeoff_work_left, hop_limit,
                     nearby_takeoff_limit, prefer_shallow_placement);
}
// Start the backward trace with the caller's Takeoff allowance, hop limit and placement depth order.
// Called by RouteDesign::driverMoving() and direct backward routing tests, including 8.35 and 8.78.

} // namespace pnr
