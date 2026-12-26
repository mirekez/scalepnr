#pragma once

#include "Crossbar.h"

#include <absl/container/flat_hash_map.h>
#include <absl/functional/function_ref.h>
#include <limits>
#include <optional>
#include <tuple>
#include <vector>

namespace fpga
{
struct Tile;
}

namespace pnr
{

// Enumerate each choice in numeric order until a visitor succeeds.
// Called by visitLocalPath(), RouteEndpoints::TerminalSearch::triedCompactPath() and visitBackwardPhysicalSources().
// Each visitor result determines whether the remaining numeric interval must be searched.
bool visitSearchRange(size_t begin, size_t end, absl::FunctionRef<bool(size_t)> visit);
// Enumerate a typed numeric candidate set in the Crossbar's selected mask width.
// Called by localSearch(), RouteEndpoints and the trace searches.
bool visitSearchNodes(const fpga::CBType &type, fpga::CBNodeNameType kind,
                const NodeMask &mask, absl::FunctionRef<bool(int)> visit);

// Offer compact Landing paths at a given DST while the sink search stays on the stack.
// Called by fastBackwardSearch() for compact Landing.
bool localSearch(fpga::CBType &type, int pin, int dst,
                 absl::FunctionRef<bool(const fpga::CBType::TerminalEntry &)> visit,
                 absl::FunctionRef<bool()> stopped);

// Collect the LOCAL nodes unavailable as transit, including packed inputs.
// Called by both traces, Moving and preemption.
NodeMask blockedTransitLocals(fpga::Tile &tile);

struct LocalEndpointNode
{
    fpga::CBNodeNameType type = fpga::CB_NODE_LOCAL;
    int value = -1;
};

// Find a path from an existing LOCAL, JOINT or DST to an input through free LOCALs and JOINTs.
// Called by appendLocalLanding(), findDistributedLocalPath() and proveConstCanUseOtherWay().
std::vector<LocalEndpointNode> localSearch(
    const fpga::Tile &tile, fpga::CBNodeNameType root_type, const NodeMask &roots,
    const NodeMask &pins, absl::FunctionRef<bool(const LocalEndpointNode &)> available,
    size_t *root_count = nullptr, size_t *visited_count = nullptr);

enum class LocalSearchDirection
{
    output,
    input,
};

struct BackwardResolveIndex;
struct RouteSearchBudget;

// Direct inverse masks for one immutable CB type, built outside tracing.
using BackwardCrossbarMasks = fpga::CBType::BackwardMasks;

struct CrossbarBridge
{
    fpga::CBNodeNameType type = fpga::CB_NODE_LOCAL;
    int node = -1;
    bool operator==(const CrossbarBridge &) const = default;
};

enum class CrossbarTransit
{
    direct,
    bridged,
    all
};

enum class SearchStep
{
    stop,
    done,
    expand
};

// The enclosing STEP has this much depth left after reserving its JUMP.
// A direct terminal consumes no intermediate nodes.
struct LocalSearchDepth
{
    size_t remaining = std::numeric_limits<size_t>::max();
    bool *cutoff = nullptr;

    // Propagate a depth rejection to the recursive pass that can retry it.
    // Called by localSearch(), visitTransitPaths() and the forward and backward endpoint checks.
    bool allows(size_t intermediates) const
    {
        if (intermediates <= remaining)
            return true;
        if (cutoff)
            *cutoff = true;
        return false;
    }
};

// A node in a pin path. Each recursive frame links back to the starting LOCAL.
struct LocalSearchNode
{
    fpga::Tile *tile;
    fpga::CBNodeNameType type;
    int node;
};

struct LocalNodePath
{
    LocalSearchNode node;
    const LocalNodePath *parent;
    size_t size = parent ? parent->size + 1 : 1;
};

class ActiveReversePath;

// Follow reverse SRC paths through at least one LOCAL after compact predecessors failed.
// Called by routeBackwardToTakeoff() with the active marks of the enclosing reverse path.
bool localSearch(fpga::Tile &tile, int src, const fpga::CBState &live,
                 BackwardResolveIndex &index, ActiveReversePath &active_path,
                 RouteSearchBudget &budget, absl::FunctionRef<bool()> stopped,
                 absl::FunctionRef<bool(const LocalNodePath &)> visit, LocalSearchDepth depth);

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

// The caller decides whether a path is available and whether to try the next alternative.
struct LocalPathSearch
{
    fpga::Coord target;
    int radius;
    const BackwardResolveIndex *incoming;
    absl::FunctionRef<SearchStep(const LocalNodePath &)> enter;
    absl::FunctionRef<bool(const LocalNodePath &, const LocalSearchNode &)> available;
    absl::FunctionRef<void(const LocalNodePath &)> exhausted;
    bool count_root = true;
    LocalSearchDirection direction = LocalSearchDirection::input;
    absl::FunctionRef<bool()> stopped = +[] { return false; };
    const NodeMask *root_reserved_joints = nullptr;
    uint8_t unleased_target_visits = 0;
    bool check_joint_deadends = true;
    bool dst_callback_runs_nested_search = false;
    const NodeMask *physical_target_joints = nullptr;
    bool *interrupted = nullptr;
    BackwardRouteDepth *depth = nullptr;
    // A sibling input can require a different assignment of the same JOINTs.
    bool assign_sibling_inputs = false;
};

// Numeric connectivity shared by local traversal and the JUMP selectors.
struct CrossbarTraversal
{
    // Visit direct successor arcs in numeric order.
    // Called by localSearch(), visitLocalPath() and route validation tests.
    static bool visitSuccessors(
        const fpga::CBType &type, fpga::CBNodeNameType from_type, int from_node,
        absl::FunctionRef<bool(fpga::CBNodeNameType, int)> visit);
    // Visit typed predecessors inside one CB, stopping on the first acceptance.
    // Called by localSearch(), visitLocalPath() and markJointDstDeadend().
    // Each sparse row owns a distinct predecessor number to emit.
    static bool predecessors(
        const fpga::CBType &type, fpga::CBNodeNameType to_type, int to_node,
        absl::FunctionRef<bool(fpga::CBNodeNameType, int)> visit,
        const NodeMask &excluded_joints = {});
    // Return the first alias for RouteEndpoints's route fragments and route tests; delegates the lookup to CrossbarTraversal::connNames.
    // Called by RouteEndpoints::connName().
    static const fpga::CBConnName *
    connName(const fpga::CBType &type, fpga::CBNodeNameType from_type,
             int from_value, fpga::CBNodeNameType to_type, int to_value);
    // Return aliases to Tech's selectConcreteConn, RouteDesign's route validation, and CrossbarTraversal::connName.
    // Called by RouteEndpoints::connNames() and CrossbarTraversal::connName().
    static const std::vector<fpga::CBConnName> *
    connNames(const fpga::CBType &type, fpga::CBNodeNameType from_type,
              int from_value, fpga::CBNodeNameType to_type, int to_value);
    // Read the loaded SRC candidates reachable from a typed Crossbar node.
    // Called by RouteEndpoints::srcNodes(), CrossbarTraversal::orderedSrcNodes(), and localSearch(), with calls in fanout_gap_replay.cpp.
    static const std::vector<uint16_t> *srcNodes(const fpga::CBType &type,
                                                 fpga::CBNodeNameType from_type,
                                                 int from_value);
    // Enumerate the mask selector's complete order for bounded RouteEndpoints callers.
    // Called by RouteEndpoints::orderedSrcNodes() and CrossbarTraversal::orderedSrcNodes().
    // Sparse SRC and jump records contribute distinct offsets to the angle ordering.
    static const std::vector<uint16_t> &orderedSrcNodes(fpga::CBType &type,
                                                        fpga::Coord angle);
    // Filter the complete numeric order for RouteEndpoints's typed-node enumeration.
    // Called by RouteEndpoints::orderedSrcNodes().
    // Reachability must be combined with the order of the angle-ranked SRC list.
    static const std::vector<uint16_t> &
    orderedSrcNodes(fpga::CBType &type, fpga::CBNodeNameType from_type,
                    int from_value, fpga::Coord angle);
    // Invert only direct numeric arcs; backward hops do not enumerate CB paths.
    // Called by RouteEndpoints::prepareBackwardTrace().
    // Each typed adjacency row contributes different reverse links to the destination masks.
    static BackwardCrossbarMasks backwardMasks(const fpga::CBType &type);
};

// Consume each typed node once per scan. Sibling assignment checks distinct lease combinations.
// Called by RouteEndpoints, visitTypedLandingEntries() and placementInputsCanGround().
bool localSearch(const LocalPathSearch &search, const LocalNodePath &path);
// Mark an exhausted JOINT when no usable DST or dedicated ingress can feed it.
// Called by visitLocalPath() and TraceRouteBackward::fastSearch().
void markJointDstDeadend(fpga::Tile &tile, int joint,
                        const BackwardResolveIndex *index, RouteSearchBudget *budget,
                        const NodeMask *reserved_joints = nullptr,
                        uint8_t typed_visits = 0);
struct ForwardSearchMasks
{
    const NodeMask &sources, &locals, &joints;
};

// One intermediate node, linked back toward the start of this Crossbar walk.
struct CrossbarPath
{
    CrossbarBridge bridge;
    const CrossbarPath *previous;
    size_t depth = previous ? previous->depth + 1 : 1;
};

// Borrow the three direct-connectivity masks for this arrival node.
// Called by TraceRouteForward::fastSearch(), with calls in angle_priority.cpp.
ForwardSearchMasks forwardSearchMasks(const fpga::CBType &type,
                                      fpga::CBNodeNameType arrival, int node);
// Select the compact JOINT chain to an exact SRC.
// Called by dumpBackwardTerminalReport(), and routeBackwardToTakeoff().
int selectJointToSrc(const fpga::Tile &tile, fpga::CBNodeNameType from_type, int from_node,
                     int src, int *joint2, bool free_joints_only = false);

// Select a free JOINT path first, with optional fallback to an occupied path.
// Called by reverseFastSearchToAnchor() and canReachLandingSource().
int selectPreferredJointToSrc(const fpga::Tile &tile, fpga::CBNodeNameType type,
                              int node, int src, int &joint2, bool allow_occupied);

// Try direct SRCs in caller order, then visit JOINTs and LOCALs without a direction filter.
// Called by ForwardJoinSearch::next() for every typed step toward its anchor.
// Each reachable departure can fail on a different continuation in the next Tile.
bool localSearch(const LocalSearchNode &from, absl::FunctionRef<int(const NodeMask &)> next_src,
                 absl::FunctionRef<bool(fpga::CBNodeNameType, int)> follow,
                 absl::FunctionRef<bool()> stopped);

// Find a free relay for an exact DST to SRC connection at the anchor.
// Called by reverseFastSearchToAnchor() and canReachLandingSource().
int findLandingLocalRelay(fpga::Tile &tile, int dst, int src,
                          absl::FunctionRef<bool(int)> already_used);

// Test the compact internal paths to one SRC whose JUMP reaches the destination.
// Called by mark_short_arrivals() when only one JUMP remains.
bool canReachLandingSource(fpga::Tile &tile, fpga::CBNodeNameType kind, int node,
                           int src, bool allow_local);

// Collect free compact departures from this node, allowing LOCAL relays at the anchor.
// Called by hasFreeDstDepartureSrc() and mark_short_arrivals().
// Each intermediate node has its own adjacency mask to add to the reachable set.
NodeMask shortLandingSources(fpga::Tile &tile, fpga::CBNodeNameType kind, int node, bool allow_local);

// Check for a departure on a compact path from the given DST.
// Called by reverseFastSearchToAnchor().
bool hasFreeDstDepartureSrc(fpga::Tile &tile, int dst);

// Check whether another LOCAL feeds this input directly or through JOINTs.
// Called by routeTileHasIncomingForLocalNodes() and supportsLocalNodes().
bool hasLocalInputEntry(const fpga::CBType &cb, int pin);

// Find the JOINTs required by all physical incoming paths to the input.
// Called by mandatoryInputJointsForTile() during placement.
NodeMask mandatoryInputJoints(const fpga::CBType &type, int local, const NodeMask &incoming_dsts);

// Read the free SRCs reachable from a connected DST for Fanout branch selection.
// Called by RouteFanouts.cpp.
NodeMask freeTransitSources(fpga::Tile &tile, int dst);
NodeMask freeTransitSources(const fpga::CBType &type, int dst,
                            const NodeMask &blocked_locals, const NodeMask &blocked_joints);

// Keep all intermediate leases active through a physical hop.
// Called by TraceRouteForward::fastSearch() and TraceRouteBackward::fastSearch().
bool withTransitLeases(fpga::Tile &tile, const CrossbarPath *path,
                       absl::FunctionRef<bool()> visit);
bool withTransitLeases(fpga::CBState &state, const CrossbarPath *path,
                       absl::FunctionRef<bool()> visit);


// Visit a mapped LOCAL's typed paths inside the current Moving Crossbar.
// Called by traceMovingConnection(), RouteDesign::sinkMoving() and RouteDesign::routeOutTry().
bool localSearch(
    fpga::Tile &tile, int local, LocalSearchDirection direction,
    absl::FunctionRef<bool(const LocalSearchNode &)> available,
    absl::FunctionRef<SearchStep(const LocalNodePath &)> visit, LocalSearchDepth depth = {});

// Reach one or all endpoints using the caller's projected occupancy and applicable deadends.
// Called by fastForwardSearch() and the mapped-pin localSearch() overload.
bool localSearch(
    fpga::Tile &tile, int local, LocalSearchDirection direction, LocalEndpointNode endpoint,
    absl::FunctionRef<bool(const LocalSearchNode &)> available,
    absl::FunctionRef<SearchStep(const LocalNodePath &)> visit, LocalSearchDepth depth,
    const NodeMask &deadends = {});

// Offer each adjacent node when the caller also has inter-Tile choices to compare.
// Called by localSearch(), the Moving connection trace, retained Landing probes and clock routing.
bool localSearch(const fpga::CBType &type, LocalSearchDirection direction, LocalEndpointNode from,
                 absl::FunctionRef<bool(fpga::CBNodeNameType, int)> visit,
                 bool locals_first = false);

// The component visitor can inspect the exact route to this node during the callback.
struct LocalArcPath
{
    fpga::CBNodeNameType type;
    int node;
    const LocalArcPath *parent = nullptr;
};

// Follow directed arcs with the parent path available for proofs and path reconstruction.
// Called by findInputPath(), fastForwardSearch() and TerminalSearch::buildDepthBounds().
bool localSearch(const fpga::CBType &type, LocalSearchDirection direction, const LocalArcPath &root,
                 absl::FunctionRef<SearchStep(const LocalArcPath &)> enter,
                 absl::FunctionRef<bool(const LocalArcPath &)> exhausted =
                     +[](const LocalArcPath &) { return false; });

// Find a constant input route without traversing a JUMP or entering an SRC.
// Called by mandatoryConstantInputJoints() and constantInputPathAvailable().
bool localSearch(const fpga::CBType &crossbar, const NodeMask &roots, const NodeMask &targets,
                 absl::FunctionRef<bool(bool, int)> available, NodeMask *path_joints = nullptr);

// Explore one Crossbar in either direction. The caller controls pruning with its own visited masks.
// Called by Moving, trace reachability checks, preemption proofs and fanout connectivity checks.
bool localSearch(const fpga::CBType &type, LocalSearchDirection direction,
                 fpga::CBNodeNameType kind, int node,
                 absl::FunctionRef<SearchStep(fpga::CBNodeNameType, int)> enter,
                 absl::FunctionRef<bool(fpga::CBNodeNameType, int)> exhausted =
                     +[](fpga::CBNodeNameType, int) { return false; });

// Try one angle-selected DST on the live reverse rows and retain the path during its continuation.
// Called by visitBackwardTransit().
bool localBackwardSearch(const fpga::CBType &type, const BackwardCrossbarMasks &reverse, int src, int dst,
                         const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                         absl::FunctionRef<bool(int, const CrossbarPath *)> visit,
                         absl::FunctionRef<bool()> stopped, LocalSearchDepth depth);

// Find one forward path per SRC in the order selected by the mesh search.
// Called by fastSearch() and fastForwardSearch().
bool localSearch(const fpga::CBType &type, fpga::CBNodeNameType arrival_type, int arrival,
                 const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                 absl::FunctionRef<int(const NodeMask &, bool)> next,
                 absl::FunctionRef<bool(int, const CrossbarPath *)> visit,
                 absl::FunctionRef<bool()> stopped, CrossbarTransit transit,
                 std::optional<absl::FunctionRef<bool(int)>> allow_bridged_exit = std::nullopt,
                 LocalSearchDepth depth = {});

enum class LocalPathOrder
{
    shortest_first,
    by_first_joint,
};

struct LocalPath
{
    int joint = -1;
    int joint2 = -1; // First JOINT on a two-JOINT path.
};

// A skipped target did not test the path. A failed proof rules out its busy JOINTs in this call.
enum class TakeoffDecision { skip, reject, accept };

// Offer compact Takeoff paths in mesh order, retaining rejections across exits in this call.
// Called by fastSearch() for placement checks and occupied departures.
bool localSearch(const fpga::Tile &tile, fpga::CBNodeNameType kind, int node,
                 const NodeMask &excluded_srcs, absl::FunctionRef<int(const NodeMask &)> next,
                 absl::FunctionRef<TakeoffDecision(int, LocalPath)> visit,
                 const NodeMask &reserved_joints);

// Visit short LOCAL-to-SRC or DST-to-LOCAL paths until one is accepted.
// Called by RouteDesign::sinkMoving(),
// attachSharedDestinationLocalFanout(), localInputPaths(), localSearch(),
// localSearchEntries() and traceMovingConnection().
bool localSearch(fpga::CBType &type, LocalSearchDirection direction,
                 int local, int jump, const NodeMask &blocked_joints,
                 absl::FunctionRef<bool(LocalPath)> visit,
                 LocalPathOrder order = LocalPathOrder::shortest_first);

// Return the first eligible path between a LOCAL and an exact SRC or DST.
// Called by CBType::canIn(), CBType::canOut(), RouteDesign::routeOutTry(),
// dumpTaskLastHopOptions(), localSearch(), targetDstCanEnterPin() and traceFixedConnection(), with calls
// in 7.1_moving_destination_find_place.cpp.
std::optional<LocalPath> localSearch(
    fpga::CBType &type, LocalSearchDirection direction, int local, int jump,
    const NodeMask &blocked_joints = {});

// Find whether an output LOCAL can reach any free SRC with a resolved jump.
// Called by CBState::hasFreeOut() and anyFreeRoutableOutputCandidate().
bool localSearch(const fpga::CBState &state, int local);

// Read the loaded SRC candidates reachable from the output LOCAL.
// Called by CrossbarTraversal::srcNodes() and isRoutableOutputLocal().
const std::vector<uint16_t> *localSearchOutputs(const fpga::CBType &type,
                                               int local);

// Check whether a LOCAL has an output path in the loaded route Tile.
// Called by RouteDesign::routePlacedConnection(), anyRoutableOutputCandidate() and supportsOutputLocalNodes().
bool isRoutableOutputLocal(const fpga::Tile &tile, int local);

// Return the derived input paths grouped by LOCAL and then ordered by DST.
// Called by RouteEndpoints::TerminalSearch::tried_compact_path(), RouteEndpoints::visitBackwardTerminals(),
// RouteDesign::failRouting(), RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// reverseFastSearchToAnchor(), dumpBackwardTerminalReport(), fixedInputHasUsablePredecessor(),
// groundFromSiblingAnchor(), landingPreemptionPath(), printMovingTerminalAlternatives(),
// routeBackwardToTakeoff(), targetPinsMayHaveUnreservedEntry() and visitTrunkLanding(), with calls in
// backwards_resolve.cpp, cb_sharing_test.cpp, docking_test.cpp, incremental_constant_packing.cpp,
// incremental_landing_packing.cpp and source_input_frontier.cpp.
const std::vector<fpga::CBType::TerminalEntry> &
localSearchEntries(fpga::CBType &type, int local);

// Materialize short paths to one input for diagnostic enumeration.
// Called by dumpTargetCandidateSummaryLog(), logBackwardJoinState() and logTargetTileEntryTable().
std::vector<LocalPath> localInputPaths(fpga::CBType &type, int local, int dst);

// Check both JOINTs against the mask of unavailable resources.
// Called by RouteDesign::sinkMoving(), canUseLocalInput(), reverseFastSearchToAnchor(),
// groundFromSiblingAnchor(), leaseLocalOutput() and targetPinsMayHaveUnreservedEntry(), with calls in
// packing_test.cpp.
inline bool terminalEntryAvoidsReservedJoints(int joint, int joint2,
                                              const NodeMask &reserved)
{
    return !reserved.testBit(joint) && !reserved.testBit(joint2);
}

// Check the occupancy of the exact input path selected by local search.
// Called by RouteEndpoints::visitBackwardTerminals(), RouteDesign::sinkMoving(),
// dumpBackwardTerminalReport(), dumpTargetCandidateSummaryLog(), dumpTaskLastHopOptions(), leaseLocalInput(),
// logBackwardJoinState(), logTargetTileEntryTable(), routeBackwardToTakeoff(), traceFixedConnection(),
// traceMovingConnection() and visitTrunkLanding(), with calls in 7.1_moving_destination_find_place.cpp.
bool canUseLocalInput(const fpga::CBState &state, int dst, int local,
                      LocalPath path, bool reuse_dst = false);

// Lease all resources of a selected DST-to-LOCAL path.
// Called by CBState::leaseIn() and commitPreparedRoute().
bool leaseLocalInput(fpga::CBState &state, int dst, int local,
                     LocalPath path, bool reuse_dst = false);

// Check and lease the SRC and JOINTs of a selected output path.
// Called by RouteDesign::routeOutTry().
bool leaseLocalOutput(fpga::CBState &state, int src, LocalPath path);

// Check whether a reached DST can enter any mapped, available pin.
// Called by dumpContinuationOptionsLog(), with calls in 2.3_trace_forward_moving_destination.cpp.
bool targetDstCanEnterPin(const fpga::Tile &tile, int dst, NodeMask pins,
                          bool reuse_dst = false);

// Check whether a compact entry or an unreserved longer JOINT chain may reach a mapped input.
// Called by traceFixedConnection().
// Each input and each predecessor JOINT has a different connectivity mask.
bool targetPinsMayHaveUnreservedEntry(const fpga::Tile &tile, NodeMask pins,
                                       const NodeMask &reserved_joints);

// Test whether an intermediate LOCAL has a directed arc to the input.
// Called by targetPinsMayHaveUnreservedEntry() and reverseFastSearchToAnchor().
bool hasLocalLandingPredecessor(const fpga::CBType &type, int pin);

} // namespace pnr
