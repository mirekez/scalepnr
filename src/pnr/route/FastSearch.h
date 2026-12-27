#pragma once

#include "SearchNodeMask.h"
#include "LocalSearch.h"
#include "RouteVisitLimit.h"
#include <absl/container/flat_hash_map.h>
#include <absl/functional/function_ref.h>
#include <array>
#include <optional>
#include <span>
#include <tuple>
#include <vector>

namespace fpga
{
struct Device;
struct CBState;
struct Tile;
struct TileJumpTarget;
struct Wire;
}

namespace pnr
{

struct BackwardResolveIndex;

// Share one depth limit across the backward Landing and the forward Takeoff.
struct BackwardRouteDepth
{
    using LandingNode = std::tuple<const fpga::Tile *, fpga::CBNodeNameType, int>;
    size_t limit;
    bool cutoff = false;
    RouteSearchBudget *budget = nullptr;
    bool first_pass = true;
    bool landing_bounds_ready = false;
    bool landing_excluded_by_overshoot = false;
    absl::flat_hash_map<LandingNode, size_t> minimum_depth;
    absl::FunctionRef<bool(const fpga::Tile &, int)> ingress_has_work =
        +[](const fpga::Tile &, int) { return true; };
    absl::FunctionRef<bool(const fpga::Tile &, size_t)> within_driver_hops =
        +[](const fpga::Tile &, size_t) { return true; };
};

// Trace dedicated LOCAL links in reverse, resuming local search inside each reached Crossbar.
// Called by visitTypedLandingEntries(), TerminalSearch::run(), placementInputsCanGround() and regression 8.118.
bool fastBackwardSearch(const BackwardResolveIndex &index, int radius,
                        const LocalPathSearch &search, const LocalNodePath &root,
                        const NodeMask *reserved_joints = nullptr, uint8_t unleased_visits = 0);

// Trace dedicated LOCAL links forward with the same path callbacks and budget across Tiles.
// Called by TraceRouteForward::traceForwardPath() and the dedicated link regression.
bool fastForwardSearch(const fpga::Device &device, int radius,
                       const LocalPathSearch &search, const LocalNodePath &root,
                       RouteSearchBudget &budget);

// Mark an exhausted JOINT when no usable DST or dedicated ingress can feed it.
// Called by fastBackwardSearch(), searchBackwardCrossbar() and TraceRouteBackward::traceBackwardPath().
void markJointDstDeadend(fpga::Tile &tile, int joint,
                        const BackwardResolveIndex *index, RouteSearchBudget *budget,
                        const NodeMask *reserved_joints = nullptr,
                        uint8_t typed_visits = 0);

struct BackwardResolveSource
{
    fpga::Tile *tile = nullptr;
    int src = -1;
    int route_jump = -1;
};

using RouteStartNode = std::tuple<fpga::Tile *, int, fpga::CBNodeNameType>;
using RouteStartNodes = std::vector<RouteStartNode>;

// Check the incoming paths to sink LOCALs or to a retained output DST.
// Called by TraceRouteForward::run(), RouteDesign::routeFanoutConnection() and MovedSourceTrunks::planReconnections().
bool fastSearchCanReachStart(BackwardResolveIndex &index, fpga::Tile &sink,
                             fpga::CBNodeNameType target_type, const NodeMask &targets,
                             std::span<const RouteStartNode> starts, size_t &work_left,
                             absl::FunctionRef<bool()> cancelled);

// Check whether both coordinate offsets fit the square search radius.
// Called by TraceRouteBackward::nearFixedDriver(), TraceRouteBackward::tryForwardJoin(),
// buildBackwardResolveIndex(), reverseFastSearchToAnchor(), fastSearchToTakeoffAnchor(), dumpBackwardTerminalReport(),
// resolveBackwardSources(), routeBackwardToTakeoff(), traceFixedConnection().
bool withinSearchWindow(fpga::Coord candidate, fpga::Coord target, int radius);

// Immutable topology for one arrival. The engine owns the traversal order.
struct BackwardIncoming
{
    std::span<const fpga::CBType::ResolvedJump> jumps{};
    std::span<const BackwardResolveSource> indexed_sources{};
    fpga::Coord arrival{};
    fpga::Device *device = nullptr;
    fpga::Tile *(*tile_at)(fpga::Device *, fpga::Coord) = nullptr;
};

using DirectionMasks = fpga::CBType::StateTable;

// Visit upstream JUMPs in heading order, finishing direct transit before bridged transit.
// Called by backward trace, blocked Takeoff, reverse Landing and angle_priority.
bool visitIncomingJumpsByAngle(const BackwardIncoming &incoming, fpga::Coord angle,
                               absl::FunctionRef<bool(const BackwardResolveSource &, CrossbarTransit)> visit,
                               absl::FunctionRef<bool()> stopped, CrossbarTransit transit = CrossbarTransit::direct);

// Visit the eligible DSTs of a terminal or compact reverse path in heading order.
// Called by reverseFastSearchToAnchor() and RouteEndpoints::visitBackwardTerminals().
bool visitDestinationsByAngle(const fpga::CBType &type, const DirectionMasks *directions, fpga::Coord angle,
                              const NodeMask &allowed, absl::FunctionRef<bool(int)> visit,
                              absl::FunctionRef<bool()> stopped);

// Offer direct departures in angle order and recheck the live mask after each refusal.
// Called by forward trace, Takeoff, visitBridgedSources(), Moving and the forward search regressions.
bool visitSourcesByAngle(const fpga::CBType &type, fpga::Coord angle, const NodeMask &allowed,
                         absl::FunctionRef<bool(int)> visit, absl::FunctionRef<bool()> stopped);

// Follow a typed Crossbar path with the same heading through each local step.
// Called by the angle priority and source order tests.
bool visitForwardJoinNodes(const LocalSearchNode &from, fpga::Coord angle,
                           absl::FunctionRef<bool(fpga::CBNodeNameType, int)> follow,
                           absl::FunctionRef<bool()> stopped);

// Resolve one SRC and run each continuation before advancing to the next physical JUMP.
// Called by forward trace, Moving, preemption and Takeoff search.
bool visitForwardJumpTargets(const fpga::Device &device, const fpga::Tile &tile, int src,
                             absl::FunctionRef<bool(const fpga::TileJumpTarget &)> visit,
                             absl::FunctionRef<bool()> stopped);

// The continuation may request a different local path if its Landing used this Crossbar.
enum class DepartureResult { rejected, accepted, change_path };

// Search one forward Crossbar including exact joins, direct SRCs, local terminals and bridges.
// Called by TraceRouteForward::traceForwardPath().
bool searchForwardCrossbar(const LocalSearchNode &from, fpga::Coord angle,
                           const NodeMask &busy, const NodeMask &excluded,
                           bool exact_first, bool direct_only, LocalSearchDepth depth,
                           absl::FunctionRef<DepartureResult(int, const CrossbarPath *, bool, bool)> depart,
                           std::optional<absl::FunctionRef<bool(int)>> terminal,
                           absl::FunctionRef<bool()> stopped,
                           const fpga::CBState *view,
                           std::optional<absl::FunctionRef<bool(int)>> allow_bridge);

// Visit SRCs by angle, optionally filtering indirect exits before building their paths.
// Called by searchForwardCrossbar() and the forward transit regressions.
bool visitForwardTransit(const fpga::CBType &type, fpga::Coord angle,
                         fpga::CBNodeNameType arrival_type, int arrival,
                         const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                         const NodeMask &blocked_sources,
                         absl::FunctionRef<bool(int, const CrossbarPath *)> visit,
                         absl::FunctionRef<bool()> stopped,
                         CrossbarTransit transit = CrossbarTransit::all,
                         std::optional<absl::FunctionRef<bool(int)>> allow_bridged_exit = std::nullopt,
                         LocalSearchDepth depth = {});

// Rank reverse predecessors by angle and offer each eligible DST once.
// Called by searchBackwardCrossbar(), angle_priority.cpp and the reverse transit tests 1.2 and 1.4.
bool visitBackwardTransit(const fpga::CBType &type, const BackwardCrossbarMasks &masks,
                          const DirectionMasks *directions, fpga::Coord angle, int src,
                          const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                          absl::FunctionRef<bool(int, const CrossbarPath *)> visit,
                          absl::FunctionRef<bool()> stopped,
                          CrossbarTransit transit = CrossbarTransit::all,
                          LocalSearchDepth depth = {});

// Pass through a predecessor Crossbar and learn exhausted JOINTs after the last refusal.
// Called by TraceRouteBackward::traceBackwardPath().
bool searchBackwardCrossbar(const LocalSearchNode &from, const BackwardCrossbarMasks &masks,
                            const DirectionMasks *directions, fpga::Coord angle, int preferred,
                            const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                            absl::FunctionRef<bool(int, const CrossbarPath *)> visit,
                            absl::FunctionRef<bool()> stopped, CrossbarTransit transit,
                            LocalSearchDepth depth, const BackwardResolveIndex &index, RouteSearchBudget *budget);

// Compute the hop increment at the current Tile.
// Called by both traces and iterativeFastSearch().
size_t fastSearchStep(fpga::Coord from, fpga::Coord destination);

// The router uses the same limit for both passes. Small synthetic fabrics
// can select distinct limits to exercise a rejected JUMP and a wider retry.
inline constexpr int default_route_overshoot_tiles = 22;
inline thread_local int route_overshoot_tiles = default_route_overshoot_tiles;
inline thread_local int held_route_overshoot_tiles = default_route_overshoot_tiles;

// Select compact Takeoffs by angle or by an exact required SRC.
// Called by routeOutTry() and visitTakeoffJumps().
bool visitTakeoffSources(fpga::Tile &tile, fpga::CBNodeNameType kind, int node, fpga::Coord angle,
                         const NodeMask &excluded_srcs, int required_src,
                         absl::FunctionRef<bool()> stopped,
                         absl::FunctionRef<TakeoffDecision(int, LocalPath)> visit,
                         const NodeMask &reserved_joints = {});

// Follow compact Takeoffs to their resolved JUMP targets for a replacement proof.
// Called by sinkMoving(), traceMovingConnectionImpl(), routeFanoutConnection() and fastSearchToTakeoffAnchor(), with calls in case42().
bool visitTakeoffJumps(fpga::Tile &tile, fpga::CBNodeNameType kind, int node, fpga::Coord aim,
                       absl::FunctionRef<bool()> stopped,
                       absl::FunctionRef<TakeoffDecision(const fpga::Wire &, fpga::Tile &)> visit,
                       const NodeMask &reserved_joints = {}, int overshoot_tiles = route_overshoot_tiles);

// Check a resolved JUMP against an overshoot allowance on each axis.
// Called by both fast traces when following a JUMP in search order.
bool jumpOvershootsTarget(fpga::Coord from, fpga::Coord to, fpga::Coord destination,
                         int overshoot_tiles = route_overshoot_tiles);

// Carry held-route bounds and report when the wider corridor can admit a rejected hop.
// Used by TraceRouteBackward and its forward Takeoff join.
struct RouteOvershoot
{
    int tiles = route_overshoot_tiles;
    bool *wider_anchor_seen = nullptr;
    std::optional<fpga::Coord> held_sink;
    bool bound_local_landing = false;

    bool rejects(fpga::Coord root, fpga::Coord from, fpga::Coord to, fpga::Coord target) const;
};

// Run up to ten depth passes under the root's existing timer and state allowance.
// Called by both traces and endpoint searches.
bool iterativeFastSearch(fpga::Coord from, fpga::Coord destination, size_t max_depth,
                         absl::FunctionRef<bool(size_t, bool &)> attempt,
                         absl::FunctionRef<bool()> stopped, size_t initial_depth = 0);

struct FailedEdgePolicy
{
    bool persist = false;
    bool retry_parent = false;
};

// Every exhausted incoming exit is remembered, even if its bit was already set.
// Used in routing_test.cpp.
//
// Advancing the parent's cursor never depends on whether the mask changed.
inline FailedEdgePolicy failedEdgePolicy(bool has_parent,
                                         bool has_incoming_jump)
{
    bool retry_parent = has_parent && has_incoming_jump;
    return {
        .persist = retry_parent,
        .retry_parent = retry_parent,
    };

}

// Keep leased source bits visible only when the caller will inspect their route owners.
// Used in routing_test.cpp.
inline NodeMask availableSourceCandidates(NodeMask candidates,
                                          const fpga::CBState &live,
                                          bool include_leased_sources)
{
    NodeMask available = candidates & ~live.src_deadend.nodes;
    if (!include_leased_sources)
    {
        available &= ~live.src_busy.nodes;
    }

    return available;
}

// Free candidates are always tried before the optional leased-source preemption phase.
// Used in routing_test.cpp.
inline bool sourceCandidateInPhase(bool leased, int phase)
{
    return phase == 0 ? !leased : leased;
}

// A route starting at a destination reuses it only when a committed trunk already owns the bit.
// Used in routing_test.cpp.
//
// A partial-route anchor is unleased and must own it.
inline bool routeStartReusesDestination(const fpga::CBState &state,
                                        bool branch_from_existing,
                                        bool start_from_dst, int dst)
{
    return branch_from_existing && start_from_dst && dst >= 0 &&
           dst < CB_MAX_NODES &&
           (state.dst_busy.nodes & (NodeMask{0, 1} << dst)) != NodeMask{};
}

} // namespace pnr
