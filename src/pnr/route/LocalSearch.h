#pragma once

#include "Crossbar.h"

#include <absl/functional/function_ref.h>
#include <optional>
#include <vector>

namespace fpga
{
struct Tile;
}

namespace pnr
{

struct LocalEndpointNode
{
    fpga::CBNodeNameType type = fpga::CB_NODE_LOCAL;
    int value = -1;
};

// Find a path from an existing LOCAL, JOINT or DST to an input through free LOCALs and JOINTs.
// Called by appendLocalGrounding(), findDistributedLocalPath() and proveConstCanUseOtherWay().
std::vector<LocalEndpointNode> localSearch(
    const fpga::Tile &tile, fpga::CBNodeNameType root_type, const NodeMask &roots,
    const NodeMask &pins, absl::FunctionRef<bool(const LocalEndpointNode &)> available,
    size_t *root_count = nullptr, size_t *visited_count = nullptr);

enum class LocalSearchDirection
{
    output,
    input,
};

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

// Visit short LOCAL-to-SRC or DST-to-LOCAL paths until one is accepted.
// Called by ForwardJoinSearch::blockedStart(), RouteDesign::sinkMoving(),
// RouteRepair::repairFromSource(), attachSharedDestinationLocalFanout(), localInputPaths(), localSearch(),
// localSearchEntries() and traceMovingConnection().
bool localSearch(fpga::CBType &type, LocalSearchDirection direction,
                 int local, int jump, const NodeMask &blocked_joints,
                 absl::FunctionRef<bool(LocalPath)> visit,
                 LocalPathOrder order = LocalPathOrder::shortest_first);

// Return the first eligible path between a LOCAL and an exact SRC or DST.
// Called by CBType::canIn(), CBType::canOut(), RouteDesign::routeOutTry(), RouteRepair::enterGap(),
// dumpTaskLastHopOptions(), selectJointToSrc(), targetDstCanEnterPin() and traceFixedConnection(), with calls
// in 7.1_moving_destination_find_place.cpp.
std::optional<LocalPath> localSearch(
    fpga::CBType &type, LocalSearchDirection direction, int local, int jump,
    const NodeMask &blocked_joints = {});

// Find whether an output LOCAL can reach any free SRC with a resolved jump.
// Called by CBState::hasFreeOut() and anyFreeRoutableOutputCandidate().
bool localSearch(const fpga::CBState &state, int local);

// Read the loaded SRC candidates reachable from the output LOCAL.
// Called by ForwardJoinSearch::blockedStart(), CrossbarTraversal::srcNodes(), RouteDesign::routeOutTry(),
// RouteDesign::visitTakeoffJumps() and isRoutableOutputLocal().
const std::vector<uint16_t> *localSearchOutputs(const fpga::CBType &type,
                                               int local);

// Check whether a LOCAL has an output path in the loaded route Tile.
// Called by RouteDesign::routePlacedConnection(), anyRoutableOutputCandidate() and supportsOutputLocalNodes().
bool isRoutableOutputLocal(const fpga::Tile &tile, int local);

// Return the derived input paths grouped by LOCAL and then ordered by DST.
// Called by RouteEndpoints::TerminalSearch::tried_compact_path(), RouteEndpoints::visitBackwardTerminals(),
// RouteDesign::failRouting(), RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// reverseFastSearchToAnchor(), dumpBackwardTerminalReport(), fixedInputHasUsablePredecessor(),
// groundFromSiblingLanding(), groundingPreemptionPath(), printMovingTerminalAlternatives(),
// routeBackwardToTakeoff(), targetPinsMayHaveUnreservedEntry() and visitTrunkGrounding(), with calls in
// backwards_resolve.cpp, cb_sharing_test.cpp, docking_test.cpp, incremental_constant_packing.cpp,
// incremental_grounding_packing.cpp and source_input_frontier.cpp.
const std::vector<fpga::CBType::TerminalEntry> &
localSearchEntries(fpga::CBType &type, int local);

// Materialize short paths to one input for diagnostic enumeration.
// Called by dumpTargetCandidateSummaryLog(), logBackwardJoinState() and logTargetTileEntryTable().
std::vector<LocalPath> localInputPaths(fpga::CBType &type, int local, int dst);

// Check both JOINTs against the mask of unavailable resources.
// Called by RouteDesign::sinkMoving(), canUseLocalInput(), reverseFastSearchToAnchor(),
// groundFromSiblingLanding(), leaseLocalOutput() and targetPinsMayHaveUnreservedEntry(), with calls in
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
// traceMovingConnection() and visitTrunkGrounding(), with calls in 7.1_moving_destination_find_place.cpp.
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
bool hasLocalGroundingPredecessor(const fpga::CBType &type, int pin);

} // namespace pnr
