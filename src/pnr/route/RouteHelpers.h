#pragma once

#include "Wire.h"
#include "TileType.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <iterator>
#include <limits>
#include <cstdint>
#include <map>
#include <span>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace fpga
{
struct Device;

// Select the occupancy mask for the requested Crossbar node namespace.
// Called by RouteCongestionTrace::blocked(), RouteCongestionTrace::sameSnapshot(),
// RouteCongestionTrace::~RouteCongestionTrace(), RouteDesign::failRouting(),
// RouteDesign::sinkMoving(), RouteDesign::preemptGroundingTerminal(),
// RouteDesign::preemptTakeoff(), attachSharedDestinationLocalFanout(), auditTileCongestionImpl(),
// dumpBackwardTerminalReport(), dumpNetRouteHistory(), groundingTerminalCuts(), printMovingCandidateState(),
// printMovingTerminalAlternatives(), traceHistoryOwnerLookup() and watchedLease(), with calls in
// moving_test.cpp, partial_preemption.cpp and route_region_replay.cpp.
NodeMask congestionNodeMask(const fpga::CBState &state, fpga::CBNodeNameType type);

} // namespace fpga

namespace rtl
{
struct Design;
}

namespace pnr
{

// Materialize a free extension of a live typed terminal without leasing its shared root again.
// Called by attachSharedDestinationLocalFanout() and the LOCAL-to-LOCAL overload.
bool appendLocalGrounding(fpga::Tile &tile, fpga::CBNodeNameType kind, int start,
                          const NodeMask &pins, const NodeMask &reserved_joints, std::vector<fpga::Wire> &path);

// Append the available LOCAL/JOINT arcs between two LOCALs of one Crossbar.
// Called by traceFixedConnection(), traceMovingConnection() and groundLocalTrunk().
bool appendLocalGrounding(fpga::Tile &tile, int start, int pin,
                          const NodeMask &reserved_joints, std::vector<fpga::Wire> &path);

// Visit route or binding indices in order with logarithmic stack depth.
// Called by RouteOwnerQueries::allMatch(), afterTileVisit(), endWithoutTilePins(), findNetRouteCutVictims(),
// firstRouteMatch(), firstTakeoffEnd(), firstTileFragment(), liveSharedPrefixLength(),
// preserveSurvivingSourcePrefix(), routeNodeCut(), routeUsesNode(), transitCutEnd(), tryGroundingReplacement(),
// unrouteNetBranch() and visitTileBindings().
// The predicate must be evaluated in index order until its first match.
template <class Match>
size_t firstRouteMatch(size_t first, size_t end, const Match &match)
{
    if (first == end)
        return end;
    if (end - first == 1)
        return match(first) ? first : end;
    const size_t middle = first + (end - first) / 2;
    const size_t left = firstRouteMatch(first, middle, match);
    return left != middle ? left : firstRouteMatch(middle, end, match);
}

// Net, binding and instance lookups.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::movingSourceNeedsRelocation(), allIncidentRoutesComplete(),
// completeFanoutSeedBindings(), completeSourceBindings(),
// hasCompleteSourceExitBinding() and incompleteMovingSourceBindings().
rtl::Module *parentModule(rtl::Inst &inst);
// Resolve the module referenced by the top instance's cell.
// Called by RouteVCC::prepareConstantDesign().
rtl::Module *topModule(const rtl::Inst &top);
// Resolve a placed instance port to a stable net endpoint reference.
// Called by attachNetRoute().
// Each connection references a port whose name must be compared.
Referable<rtl::Port> *findInstPort(rtl::Inst *inst,
                                   const std::string &port_name);
// Resolve a numeric connection designator through an append-aware module index.
// Called by RouteDesign::collectRouteTasks(), RouteDesign::driverMoving(),
// RouteDesign::movingInputTasks(), RouteDesign::prepareRouteTaskEndpoints(), RouteDesign::routeOutTry(),
// TaskCongestionDiagnostic::definition(), generatedPassthroughNeighbors(), incidentRouteNets() and
// movingFocusEndpointClosure().
rtl::Net *findNetByDesignator(rtl::Inst &inst, int designator);
// Find the physical net with the given designator in the instance's parent module.
// Called by RouteClocks::routeDesign().
// Net designators are stored on individual net objects in the parent module.
rtl::Net *findNetByDesignatorLinear(rtl::Inst &inst, int designator);
// Discard module indexes before a new routing transaction can edit existing net identities; passthrough appends are indexed incrementally within a run.
// Called by RouteDesign::routeDesign().
void resetModuleNetDesignatorIndex();
// Look up the distributed net in the same append-aware module index.
// Called by incidentRouteNets().
rtl::Net *findIndexedDistributedConstantNet(rtl::Module &module, bool one);
// Look up a module net by its exact name.
// Called by RouteVCC::prepareConstantDesign().
// Names must be compared against the module's individual net objects.
rtl::Net *findModuleNetByName(rtl::Module &module, const std::string &name);
// Locate the generated constant source of the requested polarity in the instance tree.
// Called by RouteVCC::prepareConstantDesign() and findConstantSource().
// Each child may contain a source or a subtree with the requested constant polarity.
rtl::Inst *findConstantSource(rtl::Inst &root, bool one);
// Choose a generated designator above the module's existing designators.
// Called by RouteVCC::prepareConstantDesign().
// The maximum depends on every numeric alias attached to each net.
int nextGeneratedDesignator(const rtl::Module &module);
// Check whether any device Tile supplies the requested distributed constant.
// Called by RouteVCC::prepareConstantDesign().
bool hasDistributedSources(const fpga::Device &device, bool one);
// Resolve a binding from its endpoint ports, instances and route name.
// Called by RouteDesign::collectRouteTasks(), RouteDesign::sinkMoving(),
// RouteDesign::routeDistributedLocalTask() and RouteDesign::routeFanoutConnection().
rtl::NetRouteBinding *findNetRouteBinding(rtl::Net &net, const rtl::Inst &from,
                                          const rtl::Inst &to,
                                          const std::string &from_port,
                                          const std::string &to_port,
                                          const std::string &route_name);
// Locate a binding by its owning instance and wire-vector index.
// Called by RouteDesign::routeFanoutConnection(), RouteDesign::routeNetTaskImpl() and rotateFanoutBranch().
// The owner and storage index must match the same binding record.
size_t findNetRouteBindingIndex(const rtl::Net &net, const rtl::Inst &owner,
                                size_t owner_route_index);
// Return mutable wire storage for the route matching these endpoints.
// Called by RouteDesign::failRouting(), RouteDesign::logRouteTaskDecision(),
// RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::movingSourceNeedsRelocation(), RouteDesign::performMovingRelocation(),
// RouteDesign::prepareFanoutBatchTask(), RouteDesign::repairCutRoute(), RouteDesign::routeDesign(),
// RouteDesign::routeNetTaskImpl(), RouteDesign::routeTaskBatch(), RouteDesign::routeTaskIsComplete(),
// RouteDesign::routeTaskOrFail(), RouteDesign::tryCompleteMovingSourcePrefix(),
// TaskCongestionDiagnostic::reportActiveTasks(), TaskCongestionDiagnostic::state(),
// dumpBasicUnfinishedDiagnosticsLog(), dumpRouteTask(), dumpTaskLastHopOptions() and findBoundRoute().
std::vector<fpga::Wire> *findBoundRoute(rtl::Net *net, rtl::Inst *from, rtl::Inst *to,
                                  const std::string &from_port,
                                  const std::string &to_port,
                                  const std::string &route_name);
// Return read-only wire storage for the route matching these endpoints.
// No in-tree callers.
const std::vector<fpga::Wire> *
findBoundRoute(const rtl::Net *net, const rtl::Inst *from, const rtl::Inst *to,
               const std::string &from_port, const std::string &to_port,
               const std::string &route_name);
// Find the index of a wire vector owned by the instance.
// Called by RouteDesign::sinkMoving(), RouteDesign::routeFanoutConnection(), RouteDesign::routeNetTaskImpl() and rotateFanoutBranch().
// The requested address must be compared with the address of each owned wire vector.
size_t findRouteIndex(const rtl::Inst &inst, const std::vector<fpga::Wire> *route);
// Check whether the net or the specified endpoint connection is marked void.
// Called by RouteDesign::movingInputTasks(), RouteDesign::routeNetTaskImpl(),
// RouteDesign::routeTaskIsComplete(), movingInputEndpointFailure(), netBindingIsVoid() and
// tryDirectResourceRoute().
// Only the connection for the requested port determines the endpoint's void status.
bool netEndpointIsVoid(const rtl::Net &net, rtl::Inst *endpoint,
                       const std::string &port);
// Check whether the binding's sink belongs to a void connection.
// Called by RouteDesign::requeueNet(), allIncidentRoutesComplete(),
// countIncompleteRouteBindings().
bool netBindingIsVoid(const rtl::Net &net, const rtl::NetRouteBinding &binding);
// Compare canonical physical driver pins rather than logical net aliases.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::movingSourceNeedsRelocation(), RouteDesign::sourceTreeHasCompleteExit(),
// RouteDesign::sourceTreeRouteCount(), RouteDesign::sourceTreeTouchesFinishedInst(),
// RouteDesign::unrouteSourceTree(), TaskCongestionDiagnostic::definition(),
// attachSharedDestinationLocalFanout(), completeIndexedFanoutSeedBindings(), completeSourceBindings(),
// hasCompleteSourceExitBinding(), incompleteMovingSourceBindings(), reuseCompletedMovedInput() and
// traceMovingConnection().
bool samePhysicalSource(const rtl::Inst *left, const std::string &left_port,
                        const rtl::Inst *right, const std::string &right_port);
// Return the full hierarchical instance name for stable identification.
// Called by movingClusterKey() and strictMoveCluster().
std::string stableInstName(rtl::Inst *inst);
// Collect black-box leaf instances from the design hierarchy.
// Called by RouteClocks::routeDesign() and collectLeafInsts().
// The leaves belong to separate branches of the instance hierarchy.
void collectLeafInsts(rtl::Inst &inst, std::vector<rtl::Inst *> &out);
// Recognize an instance generated as a routing passthrough.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::movingSourceNeedsRelocation(), appendAttachedPassthroughs(), appendUniquePassthroughNeighbor(),
// movingFocusEndpointClosure(), movingPlacementTarget() and passthroughMovesWithCluster().
bool isGeneratedPassthroughInst(rtl::Inst *inst);
// Check for a complete sibling route while excluding the specified binding.
// Called by RouteDesign::requeueNet().
// Each sibling's stored route must be checked independently for completeness.
bool netHasCompleteRouteExcept(rtl::Net &net, size_t skip_index);
// Test whether the binding contains a routed exit from its physical source.
// Called by RouteDesign::sourceTreeHasCompleteExit(), completeFanoutSeedBindings(),
// completeIndexedFanoutSeedBindings(), completeSourceBindings() and hasCompleteSourceExitBinding().
bool bindingHasRoutedSourceExit(const rtl::NetRouteBinding &binding);
// Check whether this physical output already has a completed source-tree exit.
// Called by RouteDesign::logRouteTaskDecision().
// Bindings on different nets must be checked against the actual physical port and wire storage.
bool hasCompleteSourceExitBinding(rtl::Inst &inst, const std::string &port);
// Tile, crossbar and endpoint checks.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::repairTaskGapsImpl(), RouteDesign::routeFanoutConnection(), RouteOwnerQueries::allMatch(),
// RouteRepair::collectSharedRepairEdges(), RouteRepair::repairFromSource(),
// attachNetRoute(), attachSharedDestinationLocalFanout(), auditRouteCompletion(), auditTileCongestionImpl(),
// canPreemptNetRouteFromNodes(), commitPreparedRoute(), dumpContinuationOptionsLog(),
// dumpRouteFragmentDiagnostics(), firstTakeoffEnd(), logBackwardJoinState(), movingConnectedPrefixSize(),
// netNodeBindingSummary(), preserveSurvivingSourcePrefix(), retainedRoutePrefixSize(),
// reuseCompletedMovedInput(), routeNodeCut(), routeUsesNode(), samePhysicalFragment(),
// srcOwnerBindingForDump() and traceHistoryOwnerLookup().
bool sameCoord(const fpga::Coord &a, const fpga::Coord &b);
// Calculate Manhattan distance between two Tile coordinates.
// Called by RouteDesign::driverMoving(), RouteDesign::routeFanoutConnection() and RouteDesign::tryCompleteMovingSourcePrefix().
int routeDistance(const fpga::Coord &a, const fpga::Coord &b);
// Recover the owning instance from its embedded Tile reference.
// Called by RouteDesign::sinkMoving(), TaskCongestionDiagnostic::definition(), dumpFailureTileContents() and siteOccupied().
rtl::Inst *instFromTileRef(RefBase<Referable<fpga::Tile>> *ref);
// Check whether another placed instance occupies the requested site.
// Called by placeClockBuffer().
// Each incoming Tile reference identifies a different placed instance and site.
bool siteOccupied(fpga::Tile &tile, int site_index);
// Match the cell type to a compatible physical site type.
// Called by endpointNodes() and placeClockBuffer().
bool compatibleSiteType(const rtl::Inst &inst, const fpga::SiteModel &site);
// Collect direction-compatible site pins, preferring exact port names.
// Called by endpointNodes() and placeClockBuffer().
// Site pins have distinct directions, names and relative match priorities.
std::vector<const fpga::Pin *> matchingPins(const fpga::SiteModel &site,
                                            const std::string &logical_port,
                                            fpga::TilePinNameType direction);
// Recognize an input or output package buffer by cell type.
// Called by RouteDesign::routeFanoutConnection(), traceFixedConnection() and traceMovingConnection().
bool isIOBEndpoint(const rtl::Inst &inst);
// Look up the cell type in the technology's I/O buffer-port table.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::moveUnfinishedDestinationImpl(), RouteDesign::driverMoving(),
// RouteDesign::performMovingRelocation(), RouteDesign::routeTaskOrFail(), makeEndpointWire(), moveTrunkSink()
// and routeTileEndpointNodes().
bool isIoBuffer(const rtl::Inst &inst,
                const std::multimap<std::string, std::string> &buffer_ports);
// Compare the physical source pin of an existing fragment with the placed output port.
// Called by sourceLocalOwnedByDifferentEndpoint().
bool sameSourceEndpoint(const fpga::Wire &existing, rtl::Inst &from,
                        const std::string &from_port, int local);
// Test whether the Tile has a physical Crossbar type.
// Called by routeTileCandidates(), supportsLocalNodes() and supportsOutputLocalNodes().
bool isConcreteRouteTile(const fpga::Tile &tile);
// Check whether the Crossbar supports any of the requested endpoint LOCALs.
// Called by routeTileCandidates() and routeTileEndpointNodes().
bool supportsLocalNodes(const fpga::Tile &tile, NodeMask nodes);
// Check whether a requested output LOCAL can drive an exit on this Crossbar.
// Called by RouteDesign::routePlacedConnection(), anyFreeRoutableOutputCandidate(),
// anyRoutableOutputCandidate(), routeTileCandidates() and routeTileEndpointNodes().
bool supportsOutputLocalNodes(const fpga::Tile &tile, NodeMask nodes);
// Resolve the physical routing Tile and return its incoming DST mask.
// Called by RouteDesign::driverMoving(), RouteDesign::repairTaskGapsImpl(), routeTileCandidates(),
// routeTileHasIncomingForLocalNodes(), traceFixedConnection(), traceMovingConnection() and
// visitTrunkGrounding().
NodeMask incomingDstMaskForRouteTile(fpga::Tile &tile);
// Test whether an incoming DST can reach any of the specified LOCALs.
// Called by routeTileCandidates().
bool routeTileHasIncomingForLocalNodes(fpga::Tile &tile, NodeMask local_nodes);
// Check whether this Tile serves the binding's placed driver.
// Called by RouteDesign::preemptTakeoff().
bool bindingFromTile(const rtl::NetRouteBinding &binding, const fpga::Tile &tile);
// Check whether this Tile serves the binding's placed sink.
// Called by RouteDesign::preemptTakeoff() and bindingGroundsInTile().
bool bindingToTile(const rtl::NetRouteBinding &binding, const fpga::Tile &tile);
// Check whether the binding's final Grounding protects an endpoint on this Tile.
// Called by RouteDesign::preemptGroundingTerminal().
bool bindingGroundsInTile(rtl::NetRouteBinding &binding, const fpga::Tile &tile);
// A resource Tile and its mapped routing CB identify the same destination.
// Called by TraceRouteForward::canFinishJump(), TraceRouteForward::isDeadend() and TraceRouteForward::next().
bool isDestinationRouteTile(const fpga::Tile &landing, fpga::Coord destination);
// Map a signed coordinate delta to a routing direction index.
// Called by offsetMatchesDirection() and routeTileCandidates().
int directionIndexForDelta(int dx, int dy);
// Check whether a physical offset points in the requested direction.
// Called by routeTileCandidates().
bool offsetMatchesDirection(int dx, int dy, int direction);
// Test whether a candidate coordinate lies inside the square RouteEndpoints window.
// No in-tree callers.
bool inDockWindow(const fpga::Coord &coord, const fpga::Coord &target,
                  int radius);
// Verify the typed wire edge against the physical device connectivity.
// Called by RouteDesign::sinkMoving(), commitPreparedRoute(), movingConnectedPrefixSize() and takeoffArcsExist().
bool numericRouteEdgeExists(const fpga::Wire &wire);

// Route fragments and retained boundaries.
// Called by RouteDesign::collectRouteTasks(), RouteDesign::logRouteTaskDecision(),
// RouteDesign::sinkMoving(), RouteDesign::performMovingRelocation(),
// RouteDesign::preemptGroundingTerminal(), RouteDesign::preemptTakeoff(),
// RouteDesign::prepareFanoutBatchTask(), RouteDesign::routeDesign(), RouteDesign::routeDistributedLocalTask(),
// RouteDesign::routeFanoutConnection(), RouteDesign::routeNetTaskImpl(), RouteDesign::routeTaskBatch(),
// RouteDesign::routeTaskIsComplete(), RouteDesign::routeTaskOrFail(),
// RouteDesign::tryCompleteMovingSourcePrefix(), TaskCongestionDiagnostic::reportActiveTasks(),
// TaskCongestionDiagnostic::state(), allIncidentRoutesComplete(), bindingGroundsInTile(),
// bindingHasRoutedSourceExit(),
// countIncompleteRouteBindings(), dumpBasicUnfinishedDiagnosticsLog(), dumpFullRoutingState(), dumpRouteTask(),
// findBoundRoute(), incompleteMovingSourceBindings(), logMalformedRouteTrees(), netHasCompleteRouteExcept(),
// proveConstCanUseOtherWay() and reuseCompletedMovedInput().
bool routeIsComplete(const std::vector<fpga::Wire> &route);
// Count Crossbar fragments in a stored route.
// Called by RouteDesign::logRouteTaskDecision(), RouteDesign::routeDesign(),
// RouteDesign::routeFanoutConnection(), RouteDesign::routeNetTaskImpl(), RouteDesign::routeTaskBatch(),
// dumpBasicUnfinishedDiagnosticsLog(), dumpFullRoutingState(), dumpRouteTask() and traceFixedConnection().
size_t routeCrossbarFragments(const std::vector<fpga::Wire> *route);
// Count privately owned Crossbar fragments in a stored route.
// Called by RouteDesign::routeFanoutConnection().
size_t routeUnsharedCrossbarFragments(const std::vector<fpga::Wire> *route);
// Numeric repair may encode the whole completed path as ROUTE_EDGEs (for example a local path through three JOINTs).
// Called by RouteDesign::movingSourceNeedsRelocation(), RouteDesign::routeFanoutConnection(),
// attachSharedDestinationLocalFanout() and bindingHasRoutedSourceExit().
bool routeHasFabricFragments(const std::vector<fpga::Wire> *route);
// Compare only routed resource identity; ownership and annotation fields may differ.
// Called by attachNetRoute(), liveSharedPrefixLength() and preserveSurvivingSourcePrefix().
bool samePhysicalFragment(const fpga::Wire &left, const fpga::Wire &right);
// Compare rejected paths independently of how each JUMP and its local arcs were stored.
// Called by traceMovingConnectionImpl(), RouteDesign::driverMoving() and case866().
bool samePhysicalPath(std::span<const fpga::Wire> left, std::span<const fpga::Wire> right);
// Query surviving geometry once per Tile, preserving shared and landing leases.
// Called by afterTileVisit() and firstTileFragment().
bool beginsTileVisit(const fpga::Wire &previous, const fpga::Wire &current);
// Find the first fragment of the Tile visit containing the specified index.
// Called by eraseRouteSuffix(), firstCutTileFragment() and retainedRoutePrefixSize().
size_t firstTileFragment(std::span<const fpga::Wire> route, size_t fragment);
// Find the first fragment after the current Tile visit.
// Called by transitCutEnd().
size_t afterTileVisit(std::span<const fpga::Wire> route, size_t fragment);
// Find the boundary immediately after the route's first Takeoff.
// Called by trimNetRouteToTakeoff().
size_t firstTakeoffEnd(const std::vector<fpga::Wire> &route);
// Find the end of a route after excluding trailing Tile pin fragments.
// Called by retainedRoutePrefixSize() and unrouteLastRouteStep().
size_t endWithoutTilePins(const std::vector<fpga::Wire> &route);
// Recover the open Tile and node from the tail of a partial route.
// Called by RouteDesign::routeDesign(), dumpContinuationOptionsLog(), dumpTaskLastHopOptions() and extendPartialRoute().
bool partialRouteEndpoint(const std::vector<fpga::Wire> &route, fpga::Tile *&tile,
                          int &local, std::string &dst_wire);
// Check whether the binding's stored route begins on a shared prefix.
// No in-tree callers.
bool routeHasSharedPrefix(rtl::NetRouteBinding &binding);
// Test whether the leading fragment of this route is shared.
// Called by RouteDesign::sinkMoving(), RouteDesign::routeFanoutConnection(), routeHasSharedBranchSuffix() and hasRetainedFanoutPrefix().
bool routeStartsWithSharedPrefix(const std::vector<fpga::Wire> *route);
// Detect the transition from a shared trunk to private branch fragments.
// No in-tree callers.
// The first private fragment after the shared prefix identifies a branch suffix.
bool routeHasSharedBranchSuffix(const std::vector<fpga::Wire> *route);
// Test whether a route includes any shared fragments.
// Called by RouteDesign::checkSharedRoutePrefixOwners().
bool routeHasSharedFragments(const std::vector<fpga::Wire> *route);

// Diagnostic names and counts.
// Called by RouteDesign::sinkMoving(), RouteDesign::performMovingRelocation(),
// RouteDesign::preemptTakeoff(), RouteDesign::routeFanoutConnection(), RouteDesign::routeOutTry(),
// RouteDesign::routePlacedConnection(), RouteDesign::routeTaskBatch(), RouteDesign::routeTaskDebugMatches(),
// RouteDesign::unrouteSourceTree(), auditMovingInputFailure(), extendPartialRoute(), routeTileCandidates(),
// traceFixedConnection() and traceMovingConnection().
// Filters are variable-length strings with separators and independent matches.
bool routeDebugMatches(const char *env_name, const std::string &text);
// Resolve a typed Crossbar node's physical name for diagnostics.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::routeFanoutConnection(), brutalLocalExitFailure(), backwardJoinPath(),
// dumpContinuationOptionsLog(), dumpFullRoutingState(), dumpRouteFragmentDiagnostics(),
// dumpTargetCandidateSummaryLog(), dumpTaskLastHopOptions(), extendPartialRoute(), logBackwardJoinAttempts(),
// logBackwardJoinState(), logMovedSuffixLeaseAudit(), logTargetTileEntryTable(), srcCandidateOwnersForDump()
// and visualizationNodeName().
std::string nodeDebugName(const fpga::Tile &tile, fpga::CBNodeNameType type,
                          int node);
// Look up the physical wire name of an ingress DST.
// Called by reverseFastSearchToAnchor(), routeBackwardToTakeoff(), terminalWires() and visitTypedGroundingEntries().
fpga::InternedString dstName(const fpga::Tile &tile, int dst);
// Decode the signed horizontal offset in a packed jump.
// No in-tree callers.
int debugJumpDeltaX(int jump);
// Decode the signed vertical offset in a packed jump.
// No in-tree callers.
int debugJumpDeltaY(int jump);
// Count the populated node positions in a mask.
// Called by countDeadendBits().
size_t countSetBits(NodeMask value);
// Count marked SRC dead ends across the device.
// Called by RouteDesign::routeDesign().
// Each Tile has its own dead-end mask whose population contributes to the total.
size_t countDeadendBits();
// Count Tiles containing at least one SRC marked as a dead end.
// Called by RouteDesign::routeDesign().
// Each Tile contributes once if any bit in its own dead-end mask is set.
size_t countDeadendTiles();


// Resource endpoints occupy both their resource tile and attached route tile.
// Called by bindingFromTile() and bindingToTile(), with calls in routing_test.cpp.
inline bool endpointRouteTileMatches(const Coord &resource,
                                     const Coord &attached, const Coord &query)
{
    return (resource.x == query.x && resource.y == query.y) ||
           (attached.x == query.x && attached.y == query.y);
}

// Resource-local node numbers are a valid route-tile fallback only when the resource and its crossbar occupy the same grid coordinate.
// Called by anyFreeRoutableOutputCandidate() and anyRoutableOutputCandidate(), with calls in routing_test.cpp.
template <typename Mask>
Mask mappedOutputCandidateNodes(Mask mapped_nodes, Mask resource_nodes,
                                bool same_coord, bool resource_nodes_supported)
{
    if (mapped_nodes == Mask{} && same_coord && resource_nodes_supported)
    {
        return resource_nodes;
    }

    return mapped_nodes;
}

// Failed speculative Generic suffixes own no live leases, so the committed prefix remains the continuation frontier without any rollback.
// Called by RouteDesign::routeNetTaskImpl(), with calls in routing_test.cpp.
inline bool failedGenericContinuationKeepsPrefix(bool fanout_stage,
                                                 bool moving_stage)
{
    return !fanout_stage && !moving_stage;
}

// Basic treats every blocked committed frontier as a deadend.
// Called by RouteDesign::routeNetTaskImpl(), with calls in routing_test.cpp.
//
// Whether the frontier lacks topology or only lacks a free resource does not change retry.
inline bool failedBasicRootNeedsBackstep(bool fanout_stage, bool moving_stage,
                                         bool root_blocked)
{
    return !fanout_stage && !moving_stage && root_blocked;
}

// Pass one reserves one takeoff.
// Called by RouteDesign::routeDesign() and RouteDesign::routeTaskBatch(), with calls in routing_test.cpp.
//
// Later passes retain a bounded retry budget; the caller stops the current turn after its first successful
// Generic suffix.
inline int routeTaskAttemptBudget(bool generic_stage, bool takeoff_sweep,
                                  int configured_budget)
{
    if (generic_stage)
    {
        return takeoff_sweep ? 1 : std::max(1, configured_budget);
    }

    return std::max(1, configured_budget);
}

// Only the initial takeoff reservation is one hop; all continuation passes retain the normal bounded five-hop incremental search.
// Called by RouteDesign::routeDesign(), with calls in routing_test.cpp.
inline int routeSuffixDepthForPass(bool generic_stage, int stage_pass,
                                   int normal_depth)
{
    if (generic_stage && stage_pass == 1)
    {
        return 1;
    }

    return std::max(1, normal_depth);
}

// Every nonterminal Generic stop conserves its unfinished tasks for the later routing stages instead of aborting the complete routing transaction.
// Called by RouteDesign::routeDesign(), with calls in routing_test.cpp.
inline bool basicStageRequiresHandoff(bool timeout_reached,
                                      bool congestion_growth,
                                      bool routing_blocked)
{
    return timeout_reached || congestion_growth || routing_blocked;
}

// Constant tasks and ordinary tasks occupy disjoint scheduler modes.
// Called by RouteDesign::routeTaskBatch(), with calls in routing_test.cpp.
//
// This is the stage barrier that prevents distributed roots becoming trunks/fanouts.
inline bool constantTaskModeIsValid(bool constant_mode, bool distributed_source)
{
    return constant_mode == distributed_source;
}

// Reorder Generic tasks with stable linear buckets.
// Called by RouteDesign::routeDesign(), with calls in routing_test.cpp.
// Iterate because queue order, task moves, and classifier callbacks require individual tasks.
//
// The initial takeoff sweep
template <typename Task, typename RouteClass>
std::array<size_t, 3> prioritizeGenericRouteTasks(std::vector<Task> &tasks,
                                                  RouteClass &&route_class,
                                                  bool prefixes_first = false)
{
    std::array<std::vector<Task>, 3> buckets;
    std::array<size_t, 3> counts{};
    for (std::vector<Task> &bucket : buckets)
    {
        bucket.reserve(tasks.size());
    }

    for (Task &task : tasks)
    {
        size_t index = std::min<size_t>(2, route_class(task));
        ++counts[index];
        buckets[index].push_back(std::move(task));
    }

    tasks.clear();
    tasks.reserve(counts[0] + counts[1] + counts[2]);
    constexpr std::array<size_t, 3> source_first{0, 1, 2};
    constexpr std::array<size_t, 3> progress_first{2, 1, 0};
    const std::array<size_t, 3> &order =
        prefixes_first ? progress_first : source_first;
    for (size_t index : order)
    {
        std::vector<Task> &bucket = buckets[index];
        tasks.insert(tasks.end(), std::make_move_iterator(bucket.begin()),
                     std::make_move_iterator(bucket.end()));
    }

    return counts;
}

// A persistent deferred pool is executable Moving work even when the focused active queue has just been cleared between cells.
// Called by RouteDesign::routeDesign(), with calls in moving_test.cpp.
inline bool routeSchedulerHasWork(bool active_work, bool moving_stage,
                                  bool deferred_moving_work)
{
    return active_work || (moving_stage && deferred_moving_work);
}

// Count passes without a new low-water mark, after preempted tasks are merged back.
// Called by RouteDesign::routeDesign(), with calls in routing_test.cpp.
//
// Completing one trunk while invalidating another is not net progress. Comparing with the best count also
// catches oscillation (6->7->6->7...), which a before/after comparison alone would keep resetting.
inline int updateBasicNoNetProgressPasses(bool basic_stage, size_t after,
                                          size_t &best_remaining, int passes)
{
    if (!basic_stage)
    {
        best_remaining = after;
        return 0;
    }

    if (after < best_remaining || after == 0)
    {
        best_remaining = after;
        return 0;
    }

    return passes + 1;
}

// Preserve the existing Basic retry allowance before source routing.
// Called by RouteDesign::routeDesign(), with calls in routing_test.cpp.
inline bool basicNetProgressRequiresHandoff(bool basic_stage, size_t remaining,
                                            int passes, int recursion_limit)
{
    return basic_stage && remaining != 0 &&
           passes >= std::max(6, recursion_limit);
}

// Track sustained Basic queue growth independently from a one-pass preemption fluctuation.
// Called by RouteDesign::routeDesign(), with calls in routing_test.cpp.
//
// Leaving Basic or shrinking the queue resets the streak.
inline size_t updateBasicGrowthPasses(bool basic_stage, size_t before,
                                      size_t after, size_t growth_passes)
{
    return basic_stage && after > before ? growth_passes + 1 : 0;
}

// One productive growth pass is tolerated.
// Called by RouteDesign::routeDesign(), with calls in routing_test.cpp.
//
// Two consecutive growth passes, or one growth pass with no completion/advance, prove preemption is diverging.
inline bool basicGrowthRequiresHandoff(bool basic_stage, size_t before,
                                       size_t after, size_t completed,
                                       size_t advanced, size_t growth_passes)
{
    return basic_stage && after > before &&
           ((completed == 0 && advanced == 0) || growth_passes >= 2);
}

} // namespace pnr

namespace pnr::route_detail
{

// Shared by the stage scheduler and Moving's physical route operations.
inline constexpr size_t FULL_NAME_LIMIT = std::numeric_limits<size_t>::max();
inline constexpr int ROUTE_POS_SOURCE = 0;
inline constexpr int ROUTE_POS_TRANSIT = 1;
inline constexpr int ROUTE_POS_FORK = 2;
// Remove route fragments and release the corresponding physical leases.
// Called by RouteDesign::routeFanoutConnection() and rotateFanoutBranch().
void releaseRouteFragments(std::vector<fpga::Wire> &route);
// Count incomplete physical bindings without changing ownership or queues.
// Called by RouteDesign::performMovingRelocation() and RouteDesign::routeDesign().
// Completion depends on the actual fragment storage of each binding in each net.
size_t countIncompleteRouteBindings(const rtl::Design &design);
// Resolve a port at a candidate resource position without placing the cell.
// Called by routeTileEndpointNodes() and RouteDesign::sinkMoving().
NodeMask routeTileEndpointNodesAt(const fpga::Tile &route_tile, const fpga::Tile &resource,
                                 rtl::Inst &inst, int pos, const std::string &port, bool output);

// Map a placed port to its candidate endpoint nodes in a routing Tile.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::driverMoving(), RouteDesign::preemptTakeoff(), RouteDesign::routeInputSourceTry(),
// RouteDesign::routeOutTry(), RouteDesign::routePlacedConnection(), anyFreeRoutableOutputCandidate(),
// anyRoutableOutputCandidate(), auditMovingInputFailure(), dumpRouteTileCandidates(),
// fixedInputHasUsablePredecessor(), movingConnectedPrefixSize(), routeTileCandidates(), routeTileInputNodes()
// and traceMovingConnection().
NodeMask routeTileEndpointNodes(const fpga::Tile &route_tile, rtl::Inst &inst,
                                const std::string &port, bool output);
// Resolve the input nodes for a placed sink on this routing Tile.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::driverMoving(), RouteDesign::routeDistributedLocalTask(),
// RouteDesign::routeFanoutConnection(), RouteDesign::routePlacedConnection(),
// RouteDesign::tryCompleteMovingSourcePrefix(), attachSharedDestinationLocalFanout(),
// auditMovingInputFailure(), dumpContinuationOptionsLog(), dumpTargetCandidateSummaryLog(),
// dumpTaskLastHopOptions(), extendPartialRoute(), logTargetTileEntryTable(), moveTrunkSink(),
// reuseCompletedMovedInput() and traceMovingConnection().
NodeMask routeTileInputNodes(const fpga::Tile &route_tile, rtl::Inst &inst,
                             const std::string &port);

// Collect distinct routing Tiles that can serve the placed endpoint.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::driverMoving(), RouteDesign::movingSourceNeedsRelocation(),
// RouteDesign::routeDistributedLocalTask(), RouteDesign::routeFanoutConnection(), RouteDesign::routeOutTry(),
// RouteDesign::routePlacedConnection(), RouteDesign::tryCompleteMovingSourcePrefix(),
// auditMovingInputFailure(), dumpRouteTileCandidates(), dumpTargetCandidateSummaryLog(), extendPartialRoute(),
// logTargetTileEntryTable(), moveTrunkSink(), reuseCompletedMovedInput() and traceMovingConnection().
std::vector<fpga::Tile *>
routeTileCandidates(rtl::Inst &inst, const std::string &port, bool output,
                    const fpga::Coord *preferred_target = nullptr);
// Records the resource pin after the router has selected the concrete LOCAL.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::driverMoving(), RouteDesign::tryCompleteMovingSourcePrefix(),
// attachSharedDestinationLocalFanout(), makeEndpointWire(), prependSourceEndpoint(), traceFixedConnection(),
// traceMovingConnection() and tryDirectResourceRoute(), with calls in Mesh.cpp.
void fillTilePinEndpoint(fpga::Wire &wire, rtl::Inst &inst, const std::string &port,
                         fpga::TilePinNameType dir);
// Adds the source resource-to-crossbar hop before the first crossbar fragment.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::routeFanoutConnection(), RouteDesign::routePlacedConnection() and traceMovingConnection().
void prependSourceEndpoint(std::vector<fpga::Wire> &route, rtl::Inst &from,
                           const std::string &from_port);
// Collect the physical nets incident on an instance, including distributed constant routes.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::movingInputTasks(), allIncidentRoutesComplete(), and
// moveTrunkSink().
std::vector<rtl::Net *>
incidentRouteNets(const std::unordered_set<rtl::Inst *> &endpoints,
                  rtl::Net *extra_net = nullptr);
// Recover the original source endpoint feeding a generated passthrough.
// Called by RouteDesign::driverMoving(), RouteDesign::performMovingRelocation(), RouteDesign::routeTaskOrFail() and completeFanoutSeedBindings().
// The passthrough's input must be identified from its connected ports.
bool passthroughInputSourceEndpoint(rtl::Inst &inst, rtl::Inst *&source_inst,
                                    std::string &source_port);
rtl::Inst *movingSourcePlacementOwner(rtl::Inst *driver);
// Test candidate routing Tiles for an available exit from the placed output.
// Called by RouteDesign::sinkMoving() and RouteDesign::routePlacedConnection().
// Each candidate Tile has its own endpoint mapping and exit connectivity.
bool anyRoutableOutputCandidate(const std::vector<fpga::Tile *> &route_tiles,
                                rtl::Inst &inst, const std::string &port,
                                NodeMask output_nodes);
// Check mapped outputs for a free physical Takeoff from this placement.
// Called by RouteDesign::movingSourceNeedsRelocation().
// Each routing Tile supplies its own mapping and output ownership.
bool anyFreeRoutableOutputCandidate(const std::vector<fpga::Tile *> &route_tiles,
                                    rtl::Inst &inst, const std::string &port,
                                    NodeMask output_nodes, rtl::Net *net);
// Find a different driver for this LOCAL in the Tile's live route bindings.
// Called by RouteDesign::driverMoving(), RouteDesign::preemptTakeoff(),
// RouteDesign::routeFanoutConnection(), RouteDesign::routeOutTry(), RouteDesign::routePlacedConnection(),
// anyFreeRoutableOutputCandidate(), traceMovingConnection() and tryDirectResourceRoute(),
// with a call in 4.5_prepared_takeoff_local_ownership.cpp.
bool sourceLocalOwnedByDifferentEndpoint(fpga::Tile &route_tile, int local,
                                         rtl::Inst &from,
                                         const std::string &from_port,
                                         rtl::Net *net);

} // namespace pnr::route_detail
