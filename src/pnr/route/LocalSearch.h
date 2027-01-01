#pragma once

#include "Crossbar.h"

#include <absl/functional/function_ref.h>
#include <limits>
#include <optional>
#include <tuple>
#include <vector>
#include <variant>

namespace fpga
{
struct Tile;
}

namespace pnr
{

// Enumerate each choice in numeric order until a visitor succeeds.
// Called by visitAllLocalPaths(), RouteEndpoints::TerminalSearch::triedCompactPath() and visitBackwardPhysicalSources().
// Each visitor result determines whether the remaining numeric interval must be searched.
bool visitAllSearchRange(size_t begin, size_t end, absl::FunctionRef<bool(size_t)> visit);
// Enumerate a typed numeric candidate set in the Crossbar's selected mask width.
// Called by visitAllLocalForward(), RouteEndpoints and the trace searches.
bool visitAllSearchNodes(const fpga::CBType &type, fpga::CBNodeNameType kind,
                const NodeMask &mask, absl::FunctionRef<bool(int)> visit);

// Offer compact Landing paths at a given DST while the sink search stays on the stack.
// Called by visitLandingEntriesByAngle() for compact Landing.
bool visitAllCompactLandingEntries(fpga::CBType &type, int pin, int dst,
                                absl::FunctionRef<bool(const fpga::CBType::TerminalEntry &)> visit,
                                absl::FunctionRef<bool()> stopped);

// Collect the LOCAL nodes unavailable as transit, including packed inputs.
// Called by both traces, Moving and preemption.
NodeMask blockedTransitLocals(fpga::Tile &tile, const fpga::CBState *view = nullptr);

struct LocalEndpointNode
{
    fpga::CBNodeNameType type = fpga::CB_NODE_LOCAL;
    int value = -1;
};

// Find a path from an existing LOCAL, JOINT or DST to an input through free LOCALs and JOINTs.
// Called by appendLocalLanding(), findDistributedLocalPath() and proveConstCanUseOtherWay().
std::vector<LocalEndpointNode> findLocalInputPath(
    const fpga::Tile &tile, fpga::CBNodeNameType root_type, const NodeMask &roots,
    const NodeMask &pins, absl::FunctionRef<bool(const LocalEndpointNode &)> available,
    size_t *root_count = nullptr, size_t *visited_count = nullptr);

enum class LocalSearchDirection
{
    output,
    input,
};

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
    // Called by visitAllLocalBackward() and visitAllLocalForward() and the forward and backward endpoint checks.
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

struct CrossbarPath;

// The caller decides whether a path is available and whether to try the next alternative.
struct LocalPathSearch
{
    absl::FunctionRef<SearchStep(const LocalNodePath &)> enter;
    absl::FunctionRef<bool(const LocalNodePath &, const LocalSearchNode &)> available;
    absl::FunctionRef<void(const LocalNodePath &)> exhausted;
    bool count_root = true;
    absl::FunctionRef<bool()> stopped = +[] { return false; };
    bool check_joint_deadends = true;
    bool dst_callback_runs_nested_search = false;
    const NodeMask *physical_target_joints = nullptr;
    bool *interrupted = nullptr;
    LocalSearchDepth depth{};
    RouteSearchBudget *parent_budget = nullptr;
    std::optional<absl::FunctionRef<size_t(const LocalSearchNode &)>> minimum_remaining;
    // A sibling input can require a different assignment of the same JOINTs.
    bool assign_sibling_inputs = false;
};

// Numeric connectivity shared by local traversal and the JUMP selectors.
struct CrossbarTraversal
{
    // Visit direct successor arcs in numeric order.
    // Called by visitAllLocalBackward() and visitAllLocalForward(), visitAllLocalPaths() and route validation tests.
    static bool visitAllSuccessors(
        const fpga::CBType &type, fpga::CBNodeNameType from_type, int from_node,
        absl::FunctionRef<bool(fpga::CBNodeNameType, int)> visit);
    // Visit typed predecessors inside one CB, stopping on the first acceptance.
    // Called by visitAllLocalBackward() and visitAllLocalForward(), visitAllLocalPaths() and markJointDstDeadend().
    // Each sparse row owns a distinct predecessor number to emit.
    static bool visitAllPredecessors(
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
    // Called by RouteEndpoints::srcNodes() and visitTakeoffSources().
    static const std::vector<uint16_t> *srcNodes(const fpga::CBType &type,
                                                 fpga::CBNodeNameType from_type,
                                                 int from_value);
    // Invert only direct numeric arcs; backward hops do not enumerate CB paths.
    // Called by RouteEndpoints::prepareBackwardTrace().
    // Each typed adjacency row contributes different reverse links to the destination masks.
    static BackwardCrossbarMasks backwardMasks(const fpga::CBType &type);
};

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
// Called by TraceRouteForward::visitAllFastForward(), with calls in angle_priority.cpp.
ForwardSearchMasks forwardSearchMasks(const fpga::CBType &type,
                                      fpga::CBNodeNameType arrival, int node);
// Select the compact JOINT chain to an exact SRC.
// Called by dumpBackwardTerminalReport(), and visitBackwardToTakeoff().
int selectJointToSrc(const fpga::Tile &tile, fpga::CBNodeNameType from_type, int from_node,
                     int src, int *joint2, bool free_joints_only = false);

// Select a free JOINT path first, with optional fallback to an occupied path.
// Called by visitAllFastPathsToAnchor().
int selectPreferredJointToSrc(const fpga::Tile &tile, fpga::CBNodeNameType type,
                              int node, int src, int &joint2, bool allow_occupied);

// Visit JOINTs and LOCALs after direct SRCs have failed.
// Called by visitAllForwardJoinNodes() for a typed arrival.
bool visitAllForwardRelays(const LocalSearchNode &from, const ForwardSearchMasks &links,
                        absl::FunctionRef<bool(fpga::CBNodeNameType, int)> follow,
                        absl::FunctionRef<bool()> stopped);

// Find a free relay for an exact DST to SRC connection at the anchor.
// Called by visitAllFastPathsToAnchor().
int findLandingLocalRelay(fpga::Tile &tile, int dst, int src, const NodeMask &blocked_locals);

// Check for a departure on a compact path from the given DST.
// Called by visitAllFastPathsToAnchor().
bool hasFreeDstDepartureSrc(fpga::Tile &tile, int dst, const NodeMask &blocked_locals);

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
// Called by TraceRouteForward::visitAllFastForward() and TraceRouteBackward::visitAllFastBackward().
bool withTransitLeases(fpga::CBState &state, const CrossbarPath *path,
                       absl::FunctionRef<bool()> visit);


// Visit a mapped LOCAL's typed paths inside the current Moving Crossbar.
// Called by visitMovingConnection(), RouteDesign::sinkMoving() and RouteDesign::routeOutTry().
bool visitAllMappedPinPaths(
    fpga::Tile &tile, int local, LocalSearchDirection direction,
    absl::FunctionRef<bool(const LocalSearchNode &)> available,
    absl::FunctionRef<SearchStep(const LocalNodePath &)> visit, LocalSearchDepth depth = {});

// Reach one or all endpoints using the caller's projected occupancy and applicable deadends.
// Called by visitAllReplacementPaths() and visitAllMappedPinPaths().
bool visitAllLocalEndpoints(
    fpga::Tile &tile, int local, LocalSearchDirection direction, LocalEndpointNode endpoint,
    absl::FunctionRef<bool(const LocalSearchNode &)> available,
    absl::FunctionRef<SearchStep(const LocalNodePath &)> visit, LocalSearchDepth depth,
    const NodeMask &deadends = {});

// Offer each adjacent node when the caller also has inter-Tile choices to compare.
// Called by visitAllLocalArcs(), the Moving connection trace, retained Landing probes and clock routing.
bool visitAllAdjacentLocalNodes(const fpga::CBType &type, LocalSearchDirection direction, LocalEndpointNode from,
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
// Called by findInputPath() and TerminalSearch::buildDepthBounds().
bool visitAllLocalArcs(const fpga::CBType &type, LocalSearchDirection direction, const LocalArcPath &root,
                       absl::FunctionRef<SearchStep(const LocalArcPath &)> enter,
                       absl::FunctionRef<bool(const LocalArcPath &)> exhausted =
                       +[](const LocalArcPath &) { return false; });

// Find a constant input route without traversing a JUMP or entering an SRC.
// Called by mandatoryConstantInputJoints() and constantInputPathAvailable().
bool findConstantInputPath(const fpga::CBType &crossbar, const NodeMask &roots, const NodeMask &targets,
                           absl::FunctionRef<bool(bool, int)> available, NodeMask *path_joints = nullptr);

// Explore one Crossbar in either direction. The caller controls pruning with its own visited masks.
// Called by Moving, trace reachability checks, preemption proofs and fanout connectivity checks.
bool visitAllLocalNodes(const fpga::CBType &type, LocalSearchDirection direction,
                        fpga::CBNodeNameType kind, int node,
                        absl::FunctionRef<SearchStep(fpga::CBNodeNameType, int)> enter,
                        absl::FunctionRef<bool(fpga::CBNodeNameType, int)> exhausted =
                        +[](fpga::CBNodeNameType, int) { return false; });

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

// Find a compact DST-to-SRC path around occupied JOINTs in the selected Crossbar state.
// Called by CBType::canJump(), findCompactPathToSrc() and visitBackwardToTakeoff().
std::optional<LocalPath> findCompactTransitPath(fpga::CBType &type, int dst, int src, const NodeMask &blocked);

// Find the compact path to the requested Takeoff SRC.
// Called by visitTakeoffSources() and selectPreferredJointToSrc().
std::optional<LocalPath> selectTakeoffPath(const fpga::Tile &tile, fpga::CBNodeNameType kind, int node,
                                           int src, const NodeMask &rejected, bool allow_occupied);

// Visit short LOCAL-to-SRC or DST-to-LOCAL paths until one is accepted.
// Called by RouteDesign::sinkMoving(),
// attachSharedDestinationLocalFanout(), localInputPaths(), findLocalPinPath(),
// localSearchEntries() and visitMovingConnection().
bool visitAllLocalPinPaths(fpga::CBType &type, LocalSearchDirection direction,
                        int local, int jump, const NodeMask &blocked_joints,
                        absl::FunctionRef<bool(LocalPath)> visit,
                        LocalPathOrder order = LocalPathOrder::shortest_first);

// Return the first eligible path between a LOCAL and an exact SRC or DST.
// Called by CBType::canIn(), CBType::canOut(), RouteDesign::routeOutTry(),
// dumpTaskLastHopOptions(), findCompactPathToSrc(), targetDstCanEnterPin() and visitFixedConnection(), with calls
// in 7.1_moving_destination_find_place.cpp.
std::optional<LocalPath> findLocalPinPath(
    fpga::CBType &type, LocalSearchDirection direction, int local, int jump,
    const NodeMask &blocked_joints = {});

// Find whether an output LOCAL can reach any free SRC with a resolved jump.
// Called by CBState::hasFreeOut() and anyFreeRoutableOutputCandidate().
bool hasFreeTakeoff(const fpga::CBState &state, int local);

// Read the loaded SRC candidates reachable from the output LOCAL.
// Called by CrossbarTraversal::srcNodes() and isRoutableOutputLocal().
const std::vector<uint16_t> *localSearchOutputs(const fpga::CBType &type,
                                               int local);

// Check whether a LOCAL has an output path in the loaded route Tile.
// Called by RouteDesign::routePlacedConnection(), anyRoutableOutputCandidate() and supportsOutputLocalNodes().
bool isRoutableOutputLocal(const fpga::Tile &tile, int local);

// Return the derived input paths grouped by LOCAL and then ordered by DST.
// Called by RouteEndpoints::TerminalSearch::tried_compact_path(), landing_detail::visitAllLeasedIngresses(),
// RouteDesign::failRouting(), RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// visitAllFastPathsToAnchor(), dumpBackwardTerminalReport(), fixedInputHasUsablePredecessor(),
// groundFromSiblingAnchor(), landingPreemptionPath(), printMovingTerminalAlternatives(),
// visitBackwardToTakeoff(), targetPinsMayHaveUnreservedEntry() and visitTrunkLanding(), with calls in
// backwards_resolve.cpp, cb_sharing_test.cpp, endpoint_search.cpp, incremental_constant_packing.cpp,
// incremental_landing_packing.cpp and source_input_frontier.cpp.
const std::vector<fpga::CBType::TerminalEntry> &
localSearchEntries(fpga::CBType &type, int local);

// Materialize short paths to one input for diagnostic enumeration.
// Called by dumpTargetCandidateSummaryLog(), logBackwardJoinState() and logTargetTileEntryTable().
std::vector<LocalPath> localInputPaths(fpga::CBType &type, int local, int dst);

// Check both JOINTs against the mask of unavailable resources.
// Called by RouteDesign::sinkMoving(), canUseLocalInput(), visitAllFastPathsToAnchor(),
// groundFromSiblingAnchor(), leaseLocalOutput() and targetPinsMayHaveUnreservedEntry(), with calls in
// packing_test.cpp.
inline bool terminalEntryAvoidsReservedJoints(int joint, int joint2,
                                              const NodeMask &reserved)
{
    return !reserved.testBit(joint) && !reserved.testBit(joint2);
}

// Check the occupancy of the exact input path selected by local search.
// Called by landing_detail::visitAllLeasedIngresses(), RouteDesign::sinkMoving(),
// dumpBackwardTerminalReport(), dumpTargetCandidateSummaryLog(), dumpTaskLastHopOptions(), leaseLocalInput(),
// logBackwardJoinState(), logTargetTileEntryTable(), visitBackwardToTakeoff(), visitFixedConnection(),
// visitMovingConnection() and visitTrunkLanding(), with calls in 7.1_moving_destination_find_place.cpp.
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
// Called by visitFixedConnection().
// Each input and each predecessor JOINT has a different connectivity mask.
bool targetPinsMayHaveUnreservedEntry(const fpga::Tile &tile, NodeMask pins,
                                       const NodeMask &reserved_joints);

// Test whether an intermediate LOCAL has a directed arc to the input.
// Called by targetPinsMayHaveUnreservedEntry() and visitAllFastPathsToAnchor().
bool hasLocalLandingPredecessor(const fpga::CBType &type, int pin);

// Each request borrows masks and callbacks for the duration of one blocking call.
// The JUMP engine supplies exit order. Local traversal never chooses a heading.
namespace route_detail { struct ActiveLocalPath; }
struct LocalPinWalk
{
    const LocalPathSearch &search;
    const LocalNodePath &root;
    route_detail::ActiveLocalPath *active = nullptr;
};

struct LocalReachability
{
    const fpga::CBType &type;
    const LocalArcPath &root;
    absl::FunctionRef<SearchStep(const LocalArcPath &)> enter;
    absl::FunctionRef<bool(const LocalArcPath &)> exhausted;
    bool locals_first = false;
};

struct MappedPinSearch
{
    fpga::Tile &tile;
    int local;
    LocalEndpointNode endpoint;
    absl::FunctionRef<bool(const LocalSearchNode &)> available;
    absl::FunctionRef<SearchStep(const LocalNodePath &)> visit;
    LocalSearchDepth depth;
    const NodeMask &deadends;
};

struct CompactPinSearch
{
    fpga::CBType &type;
    int local, jump;
    const NodeMask &blocked_joints;
    absl::FunctionRef<bool(LocalPath)> visit;
    LocalPathOrder order;
    bool enumerate_all;
    fpga::CBNodeNameType root_type = fpga::CB_NODE_LOCAL;
};

using ContinueTransit = absl::FunctionRef<bool(int, const CrossbarPath *)>;
using VisitReachableSources = absl::FunctionRef<bool(const NodeMask &, absl::FunctionRef<bool(int)>)>;
struct ForwardRelays
{
    const fpga::CBType &type;
    fpga::CBNodeNameType arrival_type;
    int arrival;
    const NodeMask &blocked_locals, &blocked_joints;
    VisitReachableSources select;
    ContinueTransit visit;
    absl::FunctionRef<bool()> stopped;
    LocalSearchDepth depth;
};

struct BackwardRelays
{
    const fpga::CBType &type;
    const BackwardCrossbarMasks &reverse;
    int src, dst;
    const NodeMask &blocked_locals, &blocked_joints;
    ContinueTransit visit;
    absl::FunctionRef<bool()> stopped;
    LocalSearchDepth depth;
};

struct TakeoffViaLocal
{
    fpga::Tile &tile;
    int src;
    fpga::CBState &live;
    const BackwardCrossbarMasks &inputs;
    const NodeMask &blocked_locals, &reserved;
    RouteSearchBudget &budget;
    absl::FunctionRef<bool()> stopped;
    absl::FunctionRef<void(int)> exhausted_joint;
    ContinueTransit visit;
    LocalSearchDepth depth;
};

struct InputExtension
{
    const fpga::CBType &type;
    fpga::CBNodeNameType root_type;
    const NodeMask &roots, &pins;
    absl::FunctionRef<bool(const LocalEndpointNode &)> available;
    std::vector<LocalEndpointNode> &path;
    size_t *root_count, *visited_count;
};

struct ReachableSources
{
    const fpga::CBType &type;
    int dst;
    const NodeMask &blocked_locals, &blocked_joints;
    NodeMask &sources;
};

using ForwardLocalRequest = std::variant<ForwardRelays, LocalPinWalk, MappedPinSearch,
                                         CompactPinSearch, LocalReachability, InputExtension, ReachableSources>;
using BackwardLocalRequest = std::variant<BackwardRelays, LocalPinWalk, MappedPinSearch,
                                          CompactPinSearch, LocalReachability, TakeoffViaLocal>;
bool visitAllLocalForward(const ForwardLocalRequest &request);
bool visitAllLocalBackward(const BackwardLocalRequest &request);

} // namespace pnr
