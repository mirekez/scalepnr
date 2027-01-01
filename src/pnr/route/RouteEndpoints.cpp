#include "RouteEndpoints.h"
#include "Device.h"
#include "RouteHelpers.h"
#include "TraceRouteCommon.h"
#include "RouteSearchBudget.h"
#include "RouteTaskTiming.h"
#include "RouteTileVisit.h"
#include "Tile.h"
#include "Wire.h"
#include "on_return.h"
#include "RouteDiagnostic.h"

namespace pnr
{
// A reverse anchor can host the driver if any linked Tile admits placement.
// Called by TraceRouteBackward::visitAllFastBackward().
bool RouteEndpoints::canPlaceAtReverseAnchor(fpga::Tile &tile, int dst,
                                       const BackwardResolveIndex &index) const
{
    const auto incoming = resolveBackwardSources(index, {tile.coord.x, tile.coord.y, dst}, true);
    return std::ranges::any_of(*incoming, [&](const auto &source)
    {
        return source.tile && canPlaceIn(*source.tile);
    });
}

// Record an occupied source only after Moving admitted its placement Tile.
// Called by TraceRouteBackward::visitAllFastBackward().
void RouteEndpoints::recordBackwardSourceBlock(BackwardTakeoffRoute &result,
                                        fpga::Tile &tile, int src) const
{
    retainBackwardBlocked(result, {{tile.coord, fpga::CB_NODE_SRC, src}});
}

// Report the first blocked reverse DST with an upstream Tile that can host the driver.
// Called by TraceRouteBackward::visitAllFastBackward().
// Each incoming SRC can lead to a distinct candidate placement Tile.
void RouteEndpoints::recordBackwardDstBlock(BackwardTakeoffRoute &result,
                                     fpga::Tile &tile, int dst,
                                     BackwardResolveIndex &index) const
{
    if (!result.blocked_reverse_cut.empty())
        return;
    const auto incoming = resolveBackwardSources(index, {tile.coord.x, tile.coord.y, dst}, true);
    const auto sources = *incoming;
    const auto source = std::ranges::find_if(sources, [&](const auto &candidate)
    {
        return candidate.tile && canPlaceIn(*candidate.tile);
    });
    if (source == sources.end())
        return;

    std::vector<fpga::RouteCutNode> cuts{{tile.coord, fpga::CB_NODE_DST, dst}};
    if (driverState(*source->tile).src_busy.nodes.testBit(source->src))
        cuts.insert(cuts.begin(),
                    {source->tile->coord, fpga::CB_NODE_SRC, source->src});
    retainBackwardBlocked(result, cuts);
}

// Check packing eligibility outside the calling search timer when a budget is supplied.
// Called by sinkMoving(), next(), tryBlockedTakeoff(), canPlaceAtReverseAnchor(),
// canProbeSink(), recordBackwardDstBlock(), and canGroundMarkedAnchor().
bool RouteEndpoints::canPlaceIn(fpga::Tile &tile, RouteSearchBudget *parent_budget) const
{
    if (!placement_allowed)
        return true;
    const RouteSearchBudget::Pause pause{parent_budget};
    return placement_allowed(tile);
}

// Moving separates three decisions that must not be collapsed into
// a single placement eligibility check:
//
//   1. Can the trace use the routing resources of this Tile?
//   2. May the sink callback inspect this arrival?
//   3. Can the moving cell actually be placed here?
//
// A Tile may provide a valid transit path even when it has no
// suitable placement for the moving cell. Rejecting the Tile from
// the routing search merely because canPlaceIn() returns false
// would discard paths that could reach a suitable Tile farther on.
//
// Normally an ineligible arrival does not need a sink callback.
// Some Moving passes, however, explicitly request inspection of
// such arrivals. In that mode the callback may examine the arrival
// without the preliminary placement predicate accepting the Tile.
// The callback remains responsible for rejecting an unsuitable
// endpoint; permission to inspect is not permission to place.
//
// Keep inspect_ineligible_arrivals independent of placement_allowed.
// In particular, the preferred-site pass can suppress ineligible
// inspections without changing the ordinary Moving search policy.
//
// This predicate controls sink inspection only. It does not grant
// access to occupied routing resources, override deadend handling,
// or authorize an endpoint placement.
// Decide whether a sink probe may inspect this arrival Tile outside the root's routing timer.
// Called by landing_detail::appendReachedLanding() and TraceRouteForward::visitAllFastForward().
bool RouteEndpoints::canProbeSink(fpga::Tile &tile, RouteSearchBudget *parent_budget) const
{
    return sink && (inspect_ineligible_arrivals ||
        canPlaceIn(tile, sink_probe_mode == SinkProbeMode::simple ? nullptr : parent_budget));
}

// Check whether the forward trace has a mapped terminal or a physical exit.
// Called by TraceRouteForward::visitAllFastForward().
bool RouteEndpoints::canContinueIn(const fpga::Tile &tile) const
{
    return terminal_tiles.empty() || !tile.cb_type ||
           !tile.cb_type->dst_by_src.values.empty() ||
           !tile.cb_type->local_by_local.values.empty() ||
           std::find(terminal_tiles.begin(), terminal_tiles.end(), &tile) !=
               terminal_tiles.end();
}

// A reserved input LOCAL may be visited only when this docking attempt can accept it as its own terminal.
// Called by TraceRouteForward::visitAllFastForward() and TraceRouteForward::tryLocalTerminal().
bool RouteEndpoints::hasLocalTerminal() const
{
    return static_cast<bool>(local_terminal);
}

// Protect an input LOCAL from use as an intermediate transit node.
// Called by TraceRouteForward::visitAllFastForward().
bool RouteEndpoints::blocksReservedTransit(fpga::Tile &tile, int node, bool root) const
{
    return !root && inputLocalReserved(tile, node);
}

// Keep terminal enumeration and its result buffer inside RouteEndpoints.
// Called by TraceRouteForward::visitAllFastForward() and TraceRouteForward::tryLocalTerminal().
// The terminal wires must be appended individually in their existing order.
//
// Validate a direct suffix and assign ownership of the arrival only after accepting it.
// Called by visitLanding() for Forward probes and nearby retained arrivals in Moving.
bool landing_detail::appendReachedLanding(const LandingDestination &destination,
                                          const LandingArrival &arrival,
                                          const DirectLandingLimits &limits)
{
    const auto &[endpoints, path] = destination;
    const auto &[tile, type, node, root_dst, terminal_only] = arrival;
    const auto &[parent_budget, depth] = limits;
    auto *sink_depth = endpoints.sink_depth;
    using namespace fpga;
    std::vector<fpga::Wire> terminal;
    const auto saved = sink_depth ? std::exchange(*sink_depth, depth) : LocalSearchDepth{};
    // Restore the enclosing placement depth after the callback finishes its own recursive work.
    // Called by appendReachedLanding() on every return.
    const on_return restore([&] { if (sink_depth) *sink_depth = saved; });
    if (type == CB_NODE_DST)
    {
        if (!endpoints.canProbeSink(tile, parent_budget))
            return false;
        const RouteSearchBudget::Pause pause{endpoints.sink_probe_mode == RouteEndpoints::SinkProbeMode::simple ? nullptr : parent_budget};
        if (!endpoints.sink(tile, node, root_dst, terminal))
            return false;
    }
    else if (type != CB_NODE_LOCAL || !endpoints.local_terminal ||
             tile.cb.local_busy.nodes.testBit(node) || tile.isPinNodeLeased(node) ||
             !endpoints.local_terminal(tile, node, terminal))
        return false;
    if (!depth.allows(route_detail::routeSearchDepth(terminal)))
        return false;
    if (terminal_only)
        for (const auto &wire : terminal)
        {
            if (wire.from == tile.coord && wire.to == tile.coord)
                continue;
            if (wire.type != fpga::Wire::WIRE_TILE_PIN)
                return false;
            const auto *from =
                fpga::Device::current().getTile(wire.from.x, wire.from.y);
            const auto *to =
                fpga::Device::current().getTile(wire.to.x, wire.to.y);
            if (!from || !to ||
                (from != &tile && from->cb_coord != tile.coord) ||
                (to != &tile && to->cb_coord != tile.coord))
                return false;
        }

    const size_t first = path.size();
    path.insert(path.end(), terminal.begin(), terminal.end());
    if (!terminal.empty() && terminal.front().type == fpga::Wire::WIRE_ROUTE_EDGE)
    {
        auto &entry = path[first];
        if (first)
        {
            auto &previous = path[first - 1];
            if (previous.type == fpga::Wire::WIRE_CROSSBAR && previous.jump >= 0 &&
                entry.from_node_type == fpga::CB_NODE_DST && entry.from_node == previous.dst &&
                entry.from == previous.to)
                previous.owns_anchor = true;
        }
        else if (type == fpga::CB_NODE_DST && !root_dst &&
                 entry.from_node_type == fpga::CB_NODE_DST && entry.from_node == node &&
                 entry.from == tile.coord)
        {
            // The retained jump's anchor was opened by a cut. This first
            // typed arc supplies its lease when the repaired route is claimed.
            entry.owns_from = true;
        }
    }
    return true;
}

// Preserve a blocked anchor for the caller's later targeted cut attempt.
// Called by TraceRouteForward::visitAllFastForward().
void RouteEndpoints::recordBlockedArrival(fpga::Tile &tile, int dst) const
{
    if (blocked_arrival)
        blocked_arrival(tile, dst);
}

// Check whether the caller supplied a free driver placement probe.
// Called by TraceRouteBackward::visitBackward() and TraceRouteBackward::visitAllFastBackward().
bool RouteEndpoints::hasDriver() const
{
    return driver_probe && static_cast<bool>(*driver_probe);
}

// Ask whether this placement can drive the reached SRC.
// Called by visitTakeoff() for TakeoffPlacement.
bool takeoff_detail::probePlacement(const TakeoffPlacement &request)
{
    const auto &[tile, src, choice, probe] = request;
    return probe && *probe && (*probe)(tile, src, choice);
}

// Offer the complete path only if the placement callback asks for it.
// Called by visitTakeoff() for TakeoffPathPlacement.
bool takeoff_detail::probePathPlacement(const TakeoffPathPlacement &request)
{
    const auto &[tile, src, choice, probe, materialize] = request;
    return probe && probe(tile, src, choice, materialize);
}

// Check an occupied departure against its exact physical arrival.
// Called by visitTakeoff() for TakeoffBlockedPlacement.
bool takeoff_detail::probeBlockedPlacement(const TakeoffBlockedPlacement &request)
{
    const auto &[tile, src, arrival_tile, arrival_dst, choice, probe] = request;
    return probe && probe(tile, src, arrival_tile, arrival_dst, choice);
}

// Check the attempt time limit and caller cancellation during forward or backward routing.
// Called by RouteEndpoints::TerminalSearch::visitTerminalIngress(), TraceRouteBackward::visitAllFastBackward(), TraceRouteBackward::tryBlockedTakeoff() and TraceRouteForward::visitAllFastForward().
bool RouteEndpoints::searchStopped() const
{
    return search_cancel && *search_cancel && (*search_cancel)();
}

// Look up the saved Crossbar state for this driver placement probe.
// Called by RouteEndpoints::driverState().
const fpga::CBState *RouteEndpoints::driverStateOverride(fpga::Tile &tile) const
{
    if (!driver_state)
        return nullptr;
    const auto found = driver_state->find(&tile);
    return found == driver_state->end() ? nullptr : &found->second;
}

// Read the driver's saved Crossbar state when present, otherwise the live Tile state.
// Called by RouteEndpoints::TerminalSearch::consider(), RouteEndpoints::recordBackwardDstBlock() and landing_detail::visitAllLeasedIngresses().
const fpga::CBState &RouteEndpoints::driverState(fpga::Tile &tile) const
{
    if (const auto *state = driverStateOverride(tile))
        return *state;
    return tile.cb;
}

// Retain the first nonempty cut reported by backward RouteEndpoints.
// Called by RouteEndpoints::recordBackwardDstBlock() and RouteEndpoints::recordBackwardSourceBlock().
void RouteEndpoints::retainBackwardBlocked(BackwardTakeoffRoute &result,
                                    const std::vector<fpga::RouteCutNode> &cuts)
{
    if (cuts.empty() || !result.blocked_reverse_cut.empty())
        return;
    result.blocked_reverse_cut = cuts;
    ++result.blocked_reverse_edges;
}

} // namespace pnr
