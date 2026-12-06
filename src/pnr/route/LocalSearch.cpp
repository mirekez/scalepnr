#include "LocalSearch.h"

#include "Tile.h"
#include "RouteSearchBudget.h"
#include "SearchNodeMask.h"

namespace pnr
{

// Enumerate the compact paths for an exact LOCAL and SRC or DST.
// Called by localSearch() and localSearchEntries().
// Each JOINT pair can have different leases or a different caller decision.
static bool visitCompactLocalPaths(fpga::CBType &type, LocalSearchDirection direction,
                                   int local, int jump, const NodeMask &blocked_joints,
                                   absl::FunctionRef<bool(LocalPath)> visit, LocalPathOrder order)
{
    const bool output = direction == LocalSearchDirection::output;
    type.ensureDerivedMasks();
    const bool direct = output ? type.local_src.get(local).nodes.testBit(jump)
                               : type.dst_local.get(jump).nodes.testBit(local);
    if (direct && visit({}))
        return true;

    const NodeMask &start = output ? type.local_joint.get(local).nodes
                                   : type.dst_joint.get(jump).nodes;
    const NodeMask &end = output ? type.src_reachable_joints.get(jump).nodes
                                 : type.local_reachable_joints.get(local).nodes;
    const NodeMask available_start = start & ~blocked_joints;
    const NodeMask available_end = end & ~blocked_joints;
    const bool shortest_first = order == LocalPathOrder::shortest_first;
    if (shortest_first && forEachSearchNode(type, fpga::CB_NODE_JOINT,
            available_start & available_end,
            [&](int joint) { return visit({joint}); }))
        return true;

    return forEachSearchNode(type, fpga::CB_NODE_JOINT, available_start,
        [&](int first)
        {
            if (!shortest_first && available_end.testBit(first) && visit({first}))
                return true;
            return forEachSearchNode(type, fpga::CB_NODE_JOINT,
                type.joint_joint.get(first).nodes & available_end,
                [&](int second) { return visit({second, first}); });
        });
}

// Visit exact LOCAL paths under an independent elapsed-time budget.
// Called by ForwardJoinSearch::blockedStart(), sinkMoving(), localSearch(),
// localInputPaths(), attachSharedDestinationLocalFanout() and traceMovingConnection().
bool localSearch(fpga::CBType &type, LocalSearchDirection direction,
                 int local, int jump, const NodeMask &blocked_joints,
                 absl::FunctionRef<bool(LocalPath)> visit, LocalPathOrder order)
{
    if (local < 0 || local >= CB_MAX_NODES || jump < 0 || jump >= CB_MAX_NODES)
        return false;

    const bool output = direction == LocalSearchDirection::output;
    RouteSearchBudget budget{output ? "localSearchOutput" : "localSearchInput"};
    RouteSearchBudget::enterSearch(&budget);
    bool matched = false;
    visitCompactLocalPaths(type, direction, local, jump, blocked_joints, [&](LocalPath path)
    {
        if (RouteSearchBudget::expired(&budget))
            return true;
        matched = visit(path);
        return matched || RouteSearchBudget::expired(&budget);
    }, order);
    return !RouteSearchBudget::expired(&budget) && matched;
}

// Select the first eligible short path between one LOCAL and one SRC or DST.
// Called by CBType::canIn(), CBType::canOut(), RouteDesign::routeOutTry(), RouteRepair::enterGap(),
// dumpTaskLastHopOptions(), selectJointToSrc(), targetDstCanEnterPin() and traceFixedConnection(), with calls
// in 7.1_moving_destination_find_place.cpp.
std::optional<LocalPath> localSearch(fpga::CBType &type,
                                    LocalSearchDirection direction, int local,
                                    int jump, const NodeMask &blocked_joints)
{
    std::optional<LocalPath> result;
    const bool found = localSearch(type, direction, local, jump, blocked_joints,
        [&](LocalPath path)
        {
            result = path;
            return true;
        });
    return found ? result : std::nullopt;
}

// Test for any free, resolved Takeoff from the output LOCAL.
// Called by CBState::hasFreeOut() and anyFreeRoutableOutputCandidate().
//
// Each surviving SRC needs its own resolved physical-landing check.
bool localSearch(const fpga::CBState &state, int local)
{
    if (!state.type || local < 0 || local >= CB_MAX_NODES)
        return false;

    RouteSearchBudget budget{"localSearchFreeTakeoff"};
    RouteSearchBudget::enterSearch(&budget);
    state.type->ensureDerivedMasks();
    const fpga::CBType &type = *state.type;
    const NodeMask unavailable = state.src_busy.nodes | state.src_deadend.nodes;
    const auto has_free_jump = [&](NodeMask sources)
    {
        return forEachSearchNode(type, fpga::CB_NODE_SRC, sources & ~unavailable,
            [&](int src)
            {
                return RouteSearchBudget::expired(&budget) || !type.dst_by_src.get(src).empty();
            });
    };
    if (has_free_jump(type.local_src.get(local).nodes))
        return !RouteSearchBudget::expired(&budget);

    const NodeMask free_joints = ~state.joint_busy.nodes;
    const bool found = forEachSearchNode(type, fpga::CB_NODE_JOINT,
        type.local_joint.get(local).nodes & free_joints,
        [&](int first)
        {
            if (has_free_jump(type.joint_reachable_srcs.get(first).nodes))
                return true;
            return forEachSearchNode(type, fpga::CB_NODE_JOINT,
                type.joint_joint.get(first).nodes & free_joints,
                [&](int second)
                {
                    return has_free_jump(type.joint_reachable_srcs.get(second).nodes);
                });
        });
    return !RouteSearchBudget::expired(&budget) && found;
}

// Read the derived LOCAL-to-SRC candidate list for a mapped output.
// Called by ForwardJoinSearch::blockedStart(), CrossbarTraversal::srcNodes(), RouteDesign::routeOutTry(),
// RouteDesign::visitTakeoffJumps() and isRoutableOutputLocal().
const std::vector<uint16_t> *localSearchOutputs(const fpga::CBType &type,
                                               int local)
{
    if (local < 0 || local >= CB_MAX_NODES)
        return nullptr;

    const auto paths = type.outgoing_srcs.find(
        {fpga::CB_NODE_LOCAL, static_cast<uint16_t>(local)});
    return paths == type.outgoing_srcs.end() ? nullptr : &paths->second;
}

// Populate the Crossbar's existing lazy table using the shared local search.
// Called by RouteEndpoints::TerminalSearch::tried_compact_path(), RouteEndpoints::visitBackwardTerminals(),
// RouteDesign::failRouting(), RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// reverseFastSearchToAnchor(), dumpBackwardTerminalReport(), fixedInputHasUsablePredecessor(),
// groundFromSiblingLanding(), groundingPreemptionPath(), printMovingTerminalAlternatives(),
// routeBackwardToTakeoff(), targetPinsMayHaveUnreservedEntry() and visitTrunkGrounding(), with calls in
// backwards_resolve.cpp, cb_sharing_test.cpp, docking_test.cpp, incremental_constant_packing.cpp,
// incremental_grounding_packing.cpp and source_input_frontier.cpp.
//
// Each DST can contribute several ordered paths with different JOINTs.
const std::vector<fpga::CBType::TerminalEntry> &
localSearchEntries(fpga::CBType &type, int local)
{
    static const std::vector<fpga::CBType::TerminalEntry> empty;
    if (local < 0 || local >= CB_MAX_NODES)
        return empty;

    type.ensureDerivedMasks();
    auto &paths = type.terminal_entries_by_local[static_cast<uint16_t>(local)];
    if (!paths.empty())
        return paths;

    const NodeMask &incoming = type.dsts_reaching_local.get(local).nodes;
    forEachSearchNode(type, fpga::CB_NODE_DST, incoming,
        [&](int dst)
        {
            visitCompactLocalPaths(type, LocalSearchDirection::input, local, dst, {},
                [&](LocalPath path)
                {
                    paths.push_back({static_cast<uint16_t>(dst),
                                     static_cast<int16_t>(path.joint),
                                     static_cast<int16_t>(path.joint2)});
                    return false;
                }, LocalPathOrder::shortest_first);
            return false;
        });
    return paths;
}

// Collect all paths for a single exact input, in local-search order.
// Called by dumpTargetCandidateSummaryLog(), logBackwardJoinState() and logTargetTileEntryTable().
std::vector<LocalPath> localInputPaths(fpga::CBType &type, int local, int dst)
{
    std::vector<LocalPath> paths;
    localSearch(type, LocalSearchDirection::input, local, dst, {},
        [&](LocalPath path)
        {
            paths.push_back(path);
            return false;
        });
    return paths;
}

bool canUseLocalInput(const fpga::CBState &state, int dst, int local,
                      LocalPath path, bool reuse_dst)
{
    return (reuse_dst || !state.dst_busy.nodes.testBit(dst)) &&
           !state.local_busy.nodes.testBit(local) &&
           terminalEntryAvoidsReservedJoints(path.joint, path.joint2,
                                              state.joint_busy.nodes);
}
// Validate the live leases of an exact input path after local search selects it.
// Called by RouteEndpoints::visitBackwardTerminals(), RouteDesign::sinkMoving(),
// dumpBackwardTerminalReport(), dumpTargetCandidateSummaryLog(), dumpTaskLastHopOptions(), leaseLocalInput(),
// logBackwardJoinState(), logTargetTileEntryTable(), routeBackwardToTakeoff(), traceFixedConnection(),
// traceMovingConnection() and visitTrunkGrounding(), with calls in 7.1_moving_destination_find_place.cpp.

// Apply an available DST-to-LOCAL lease in place.
// Called by CBState::leaseIn() and commitPreparedRoute().
bool leaseLocalInput(fpga::CBState &state, int dst, int local,
                     LocalPath path, bool reuse_dst)
{
    if (!canUseLocalInput(state, dst, local, path, reuse_dst))
        return false;

    state.dst_busy.nodes.setBit(dst);
    state.local_busy.nodes.setBit(local);
    if (path.joint >= 0)
        state.joint_busy.nodes.setBit(path.joint);
    if (path.joint2 >= 0)
        state.joint_busy.nodes.setBit(path.joint2);
    return true;
}

// Reserve the selected output SRC and its JOINTs for a packing attempt.
// Called by RouteDesign::routeOutTry().
bool leaseLocalOutput(fpga::CBState &state, int src, LocalPath path)
{
    if (state.src_busy.nodes.testBit(src) ||
        !terminalEntryAvoidsReservedJoints(path.joint, path.joint2,
                                           state.joint_busy.nodes))
        return false;

    state.src_busy.nodes.setBit(src);
    if (path.joint >= 0)
        state.joint_busy.nodes.setBit(path.joint);
    if (path.joint2 >= 0)
        state.joint_busy.nodes.setBit(path.joint2);
    return true;
}

// Check for a free ingress from this DST to any mapped input pin.
// Called by dumpContinuationOptionsLog(), with calls in 2.3_trace_forward_moving_destination.cpp.
//
// Each eligible pin has its own incoming JOINT mask.
bool targetDstCanEnterPin(const fpga::Tile &tile, int dst, NodeMask pins,
                          bool reuse_dst)
{
    if (!tile.cb_type || dst < 0 || dst >= CB_MAX_NODES ||
        (!reuse_dst && tile.cb.dst_busy.nodes.testBit(dst)))
        return false;

    return forEachSearchNode(*tile.cb_type, fpga::CB_NODE_LOCAL,
        pins & ~(tile.pin_state.leased_nodes | tile.cb.local_busy.nodes),
            [&](int pin)
            {
                return localSearch(*tile.cb_type, LocalSearchDirection::input,
                                   pin, dst, tile.cb.joint_busy.nodes |
                                      tile.cb.joint_dst_deadend.nodes).has_value();
            });
}

// Admit pins with a possible compact or typed Grounding path.
// Called by traceFixedConnection().
// Each input and each predecessor has a different connectivity mask.
bool targetPinsMayHaveUnreservedEntry(const fpga::Tile &tile, NodeMask pins,
                                       const NodeMask &reserved_joints)
{
    if (!tile.cb_type)
        return false;

    const NodeMask &incoming = tile.incoming_dst_nodes;
    const NodeMask unavailable = reserved_joints | tile.cb.joint_dst_deadend.nodes;
    return forEachSearchNode(*tile.cb_type, fpga::CB_NODE_LOCAL, pins,
        [&](int pin)
        {
            for (const auto &entry : localSearchEntries(*tile.cb_type, pin))
            {
                if ((incoming == NodeMask{} || incoming.testBit(entry.dst)) &&
                    terminalEntryAvoidsReservedJoints(entry.joint, entry.joint2,
                                                      unavailable))
                    return true;
            }

            if (hasLocalGroundingPredecessor(*tile.cb_type, pin))
                return true;

            // Full Grounding checks the entire chain when the forward trace is in range.
            const auto last = tile.cb_type->local_reachable_joints.get(pin).nodes & ~unavailable;
            if (last != NodeMask{})
            {
                for (const auto &[joint, row] : tile.cb_type->joint_joint.values)
                    if (!unavailable.testBit(joint) && (row.nodes & last) != NodeMask{})
                        return true;
                for (const auto &[local, row] : tile.cb_type->local_joint.values)
                    if ((row.nodes & last) != NodeMask{})
                        return true;
            }

            return false;
        });
}

// Test whether an intermediate LOCAL has a directed arc to the input.
// Called by targetPinsMayHaveUnreservedEntry() and reverseFastSearchToAnchor().
// The outgoing table stores a separate destination mask for each LOCAL.
bool hasLocalGroundingPredecessor(const fpga::CBType &type, int pin)
{
    for (const auto &[local, row] : type.local_local.values)
        if (local != pin && row.nodes.testBit(pin))
            return true;
    return false;
}

} // namespace pnr

// Keep the Crossbar's exact output-query interface on the shared local search.
// Used in cb_sharing_test.cpp, incremental_constant_packing.cpp, incremental_grounding_packing.cpp and routing_test.cpp.
bool fpga::CBType::canOut(int local, int src, int, int &joint, int *first_joint)
{
    const auto path = pnr::localSearch(*this, pnr::LocalSearchDirection::output,
                                       local, src);
    joint = path ? path->joint : -1;
    if (first_joint)
        *first_joint = path ? path->joint2 : -1;
    return path.has_value();
}

// Keep the Crossbar's exact input-query interface on the shared local search.
// Used in cb_sharing_test.cpp, incremental_constant_packing.cpp, incremental_grounding_packing.cpp and routing_test.cpp.
bool fpga::CBType::canIn(int dst, int local, int &joint, int *first_joint)
{
    const auto path = pnr::localSearch(*this, pnr::LocalSearchDirection::input,
                                       local, dst);
    joint = path ? path->joint : -1;
    if (first_joint)
        *first_joint = path ? path->joint2 : -1;
    return path.has_value();
}

// Keep the Crossbar's free output query available to its existing callers.
// Used in cb_sharing_test.cpp, moving_test.cpp and routing_test.cpp.
bool fpga::CBState::hasFreeOut(int local)
{
    return pnr::localSearch(*this, local);
}

// Keep the Crossbar's direct and single-JOINT input leasing interface.
// Used in incremental_constant_packing.cpp and incremental_grounding_packing.cpp.
bool fpga::CBState::leaseIn(int dst, int local, int joint)
{
    if (dst < 0 || dst >= CB_MAX_NODES || local < 0 || local >= CB_MAX_NODES ||
        joint >= CB_MAX_NODES)
        return false;

    return pnr::leaseLocalInput(*this, dst, local, {joint});
}
