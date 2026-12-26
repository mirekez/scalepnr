#include "LocalSearch.h"
#include <absl/container/inlined_vector.h>
#ifdef SCALEPNR_DEVICE_ROUTE_SEARCH
#include "RouteEndpoints.h"
#include "ActiveReversePath.h"
#include "InputRepairBudget.h"
#include "RouteDiagnostic.h"
#include "RouteTileVisit.h"
#include "TraceRouteCommon.h"
#endif

#include <algorithm>
#include <unordered_map>

#include "Tile.h"
#include "RouteSearchBudget.h"
#include "RouteSearchStack.h"
#include "SearchNodeMask.h"

namespace pnr
{

std::vector<LocalEndpointNode> localSearch(
    const fpga::Tile &tile, fpga::CBNodeNameType root_type, const NodeMask &roots,
    const NodeMask &pins, absl::FunctionRef<bool(const LocalEndpointNode &)> available,
    size_t *root_count, size_t *visited_count)
{
    using namespace fpga;
    if (!tile.cb_type || roots == NodeMask{} || pins == NodeMask{} ||
        (root_type != CB_NODE_LOCAL && root_type != CB_NODE_JOINT && root_type != CB_NODE_DST))
        return {};

    // This is a multi-source, unweighted breadth-first search
    // of the local routing graph.
    //
    // All mapped starting resources belong to the initial
    // search layer. Each subsequent layer represents one
    // additional routing arc. Short paths are therefore
    // considered naturally, without a separate short-path
    // search or a fixed maximum preferred path length.
    //
    // The first discovery of a resource determines its
    // parent. Alternative paths to an already encountered
    // resource are not retained or compared.
    //
    // IMPORTANT: The visited-resource representation assumes
    // that resource availability is a stable, node-based
    // property for the duration of this search.
    //
    // In particular, a successor is marked as seen before
    // its availability is tested. A resource rejected through
    // one predecessor will not be reconsidered through a
    // different predecessor.
    //
    // Do not introduce predecessor-dependent permissions,
    // path-dependent resource availability or accumulated
    // routing costs without revisiting the search state,
    // visited-resource representation and parent selection.
    //
    // Breadth-first traversal minimizes the number of arcs
    // for a reachable destination within this search, subject
    // to the applicable execution limits. It does not compare
    // paths returned by separate search invocations.
    //
    // LOCAL successors are enumerated before JOINT successors
    // for each parent. This ordering is not a resource
    // scarcity policy and does not guarantee preservation
    // of JOINTs needed by other routing tasks.
    //
    // If resource scarcity or congestion becomes part of
    // the routing objective, the search must support the
    // corresponding cost comparison and reconsideration of
    // previously discovered resources.
    //
    // Graph connectivity is supplied by numeric adjacency
    // masks. Keep architecture-specific resource names and
    // textual classification out of the traversal algorithm.
    RouteSearchBudget budget{"localSearch"};
    RouteSearchBudget::enterSearch(&budget);
    const auto &cb = *tile.cb_type;
    std::vector<LocalEndpointNode> path;
    NodeMask explored_locals, explored_joints;
    struct StepNode
    {
        LocalEndpointNode node;
        const StepNode *parent;
    };
    using Layer = absl::InlinedVector<StepNode, 8>;
    Layer start;
    forEachSearchNode(cb, root_type, roots, [&](int root)
    {
        if (root_count)
            ++*root_count;
        start.push_back({{root_type, root}, nullptr});
        if (root_type == CB_NODE_LOCAL)
            explored_locals.setBit(root);
        if (root_type == CB_NODE_JOINT)
            explored_joints.setBit(root);
        return false;
    });
    // Put every eligible root in the same initial STEP.
    // Called by localSearch() for each bit in the mapped root mask.

    // Same-Tile STEP is one. Finish the current depth before trying another intermediate node.
    // Called from the root mask and recursively for each reachable layer.
    // Each parent must be kept to reproduce the selected path and its individual leases.
    const auto walk = [&](const auto &self, const Layer &level) -> void
    {
        if (!routeSearchHasStackRoom())
            return;
        Layer next;
        for (const auto &item : level)
        {
            if (!budget.consumeState() || RouteSearchBudget::expired(&budget))
                return;
            if (visited_count)
                ++*visited_count;
            const auto node = item.node;
            if (node.type == CB_NODE_LOCAL && pins.testBit(node.value))
            {
                for (auto *part = &item; part; part = part->parent)
                    path.push_back(part->node);
                return;
            }
            const auto &locals = node.type == CB_NODE_LOCAL ? cb.local_local.get(node.value).nodes :
                                 node.type == CB_NODE_JOINT ? cb.joint_local.get(node.value).nodes :
                                                             cb.dst_local.get(node.value).nodes;
            const auto &joints = node.type == CB_NODE_LOCAL ? cb.local_joint.get(node.value).nodes :
                                 node.type == CB_NODE_JOINT ? cb.joint_joint.get(node.value).nodes :
                                                             cb.dst_joint.get(node.value).nodes;
            const auto follow = [&](CBNodeNameType kind, const NodeMask &nodes, NodeMask &seen)
            {
                forEachSearchNode(cb, kind, nodes & ~seen, [&](int id)
                {
                    const LocalEndpointNode child{kind, id};
                    seen.setBit(id);
                    if (available(child))
                        next.push_back({child, &item});
                    return false;
                });
            };
            // Add each free node once at its first reachable depth.
            // Called by walk() for the LOCAL and JOINT successor masks.
            follow(CB_NODE_LOCAL, locals, explored_locals);
            follow(CB_NODE_JOINT, joints, explored_joints);
        }
        if (!next.empty())
            self(self, next);
    };
    walk(walk, start);
    std::ranges::reverse(path);
    return path;
}
// Search one Crossbar from a retained terminal or a set of mapped LOCAL roots.
// Called by appendLocalLanding(), findDistributedLocalPath() and proveConstCanUseOtherWay().

// Enumerate the compact paths for an exact LOCAL and SRC or DST.
// Called by localSearch() and localSearchEntries().
// Each JOINT pair can have different leases or a different caller decision.
static bool visitCompactLocalPaths(fpga::CBType &type, LocalSearchDirection direction,
                                   int local, int jump, const NodeMask &blocked_joints,
                                   absl::FunctionRef<bool(LocalPath)> visit, LocalPathOrder order,
                                   bool enumerate_all = false)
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
    NodeMask available_start = start & ~blocked_joints;
    NodeMask available_end = end & ~blocked_joints;
    const auto offer = [&](int joint, int before = -1)
    {
        if (!enumerate_all)
        {
            available_start.clearBit(joint);
            available_end.clearBit(joint);
        }
        return visit({joint, before});
    };
    // Consume a terminal JOINT before invoking the routing callback.
    // Called for one-hop and two-hop paths in visitCompactLocalPaths().
    const bool shortest_first = order == LocalPathOrder::shortest_first;
    if (shortest_first && forEachSearchNode(type, fpga::CB_NODE_JOINT,
            available_start & available_end, [&](int joint) { return offer(joint); }))
        return true;

    return forEachSearchNode(type, fpga::CB_NODE_JOINT, available_start,
        [&](int first)
        {
            if (!available_start.testBit(first))
                return false;
            if (!shortest_first && available_end.testBit(first))
            {
                const bool accepted = offer(first);
                if (accepted || !enumerate_all)
                    return accepted;
            }
            return forEachSearchNode(type, fpga::CB_NODE_JOINT,
                type.joint_joint.get(first).nodes & available_end,
                [&](int second) { return offer(second, first); });
        });
}
// Offer each reachable terminal JOINT once per search while preserving complete topology enumeration.
// Called by localSearch(), localSearchEntries() and localInputPaths().
// Each reached JOINT needs a callback with the predecessor that reached it.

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
        if (!budget.consumeState() || RouteSearchBudget::expired(&budget))
            return true;
        matched = visit(path);
        return matched || RouteSearchBudget::expired(&budget);
    }, order);
    return !RouteSearchBudget::expired(&budget) && matched;
}
// Visit exact LOCAL paths under an independent state and time budget.
// Called by sinkMoving(), localSearch(),
// localInputPaths(), attachSharedDestinationLocalFanout() and traceMovingConnection().

// Select the first eligible short path between one LOCAL and one SRC or DST.
// Called by CBType::canIn(), CBType::canOut(), RouteDesign::routeOutTry(), RouteRepair::enterGap(),
// dumpTaskLastHopOptions(), localSearch(), targetDstCanEnterPin() and traceFixedConnection(), with calls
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

bool localSearch(const fpga::CBState &state, int local)
{
    if (!state.type || local < 0 || local >= CB_MAX_NODES)
        return false;

    RouteSearchBudget budget{"localSearchFreeTakeoff"};
    RouteSearchBudget::enterSearch(&budget);
    state.type->ensureDerivedMasks();
    const fpga::CBType &type = *state.type;
    const NodeMask unavailable = state.src_busy.nodes | state.src_deadend.nodes;
    bool found = false;
    const auto has_free_jump = [&](NodeMask sources)
    {
        return forEachSearchNode(type, fpga::CB_NODE_SRC, sources & ~unavailable,
            [&](int src)
            {
                if (!budget.consumeState() || RouteSearchBudget::expired(&budget))
                    return true;
                found = !type.dst_by_src.get(src).empty();
                return found;
            });
    };
    if (has_free_jump(type.local_src.get(local).nodes))
        return found && !RouteSearchBudget::expired(&budget);

    const NodeMask free_joints = ~state.joint_busy.nodes;
    forEachSearchNode(type, fpga::CB_NODE_JOINT,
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
// Test for any free, resolved Takeoff from the output LOCAL.
// Called by CBState::hasFreeOut() and anyFreeRoutableOutputCandidate().
// Each surviving SRC needs its own resolved physical-anchor check.

// Read the derived LOCAL-to-SRC candidate list for a mapped output.
// Called by CrossbarTraversal::srcNodes() and isRoutableOutputLocal().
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
// groundFromSiblingAnchor(), landingPreemptionPath(), printMovingTerminalAlternatives(),
// routeBackwardToTakeoff(), targetPinsMayHaveUnreservedEntry() and visitTrunkLanding(), with calls in
// backwards_resolve.cpp, cb_sharing_test.cpp, docking_test.cpp, incremental_constant_packing.cpp,
// incremental_landing_packing.cpp and source_input_frontier.cpp.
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
                }, LocalPathOrder::shortest_first, /*enumerate_all=*/true);
            return false;
        });
    return paths;
}

// Collect all paths for a single exact input, in local-search order.
// Called by dumpTargetCandidateSummaryLog(), logBackwardJoinState() and logTargetTileEntryTable().
std::vector<LocalPath> localInputPaths(fpga::CBType &type, int local, int dst)
{
    std::vector<LocalPath> paths;
    if (local >= 0 && local < CB_MAX_NODES && dst >= 0 && dst < CB_MAX_NODES)
        visitCompactLocalPaths(type, LocalSearchDirection::input, local, dst, {},
            [&](LocalPath path)
            {
                paths.push_back(path);
                return false;
            }, LocalPathOrder::shortest_first, /*enumerate_all=*/true);
    return paths;
}
// Return every physical input path independently of routing callback refusals.
// Called by route diagnostics in RouteDesign.cpp and RouteDump.cpp.

bool localSearch(fpga::CBType &type, int pin, int dst,
                 absl::FunctionRef<bool(const fpga::CBType::TerminalEntry &)> visit,
                 absl::FunctionRef<bool()> stopped)
{
    bool accepted = false;
    visitCompactLocalPaths(type, LocalSearchDirection::input, pin, dst, {}, [&](LocalPath path)
    {
        if (stopped())
            return true;
        accepted = visit({static_cast<uint16_t>(dst), static_cast<int16_t>(path.joint),
                          static_cast<int16_t>(path.joint2)});
        return accepted;
    }, LocalPathOrder::shortest_first, /*enumerate_all=*/true);
    return accepted;
}
// Keep each compact Landing path live while its upstream continuation runs.
// Called by fastBackwardSearch() for compact Landing.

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
// traceMovingConnection() and visitTrunkLanding(), with calls in 7.1_moving_destination_find_place.cpp.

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

// Admit pins with a possible compact or typed Landing path.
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

            if (hasLocalLandingPredecessor(*tile.cb_type, pin))
                return true;

            // Full Landing checks the entire chain when the forward trace is in range.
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
bool hasLocalLandingPredecessor(const fpga::CBType &type, int pin)
{
    for (const auto &[local, row] : type.local_local.values)
        if (local != pin && row.nodes.testBit(pin))
            return true;
    return false;
}

using namespace fpga;

// Return the first alias for RouteEndpoints's route fragments and route tests; delegates the lookup to CrossbarTraversal::connNames.
// Called by RouteEndpoints::connName().
const CBConnName *CrossbarTraversal::connName(const CBType &type,
                                       CBNodeNameType from_type, int from_value,
                                       CBNodeNameType to_type, int to_value)
{
    const std::vector<CBConnName> *conns =
        connNames(type, from_type, from_value, to_type, to_value);
    if (!conns || conns->empty())
    {
        return nullptr;
    }

    return &conns->front();
}

// Return aliases to Tech's selectConcreteConn, RouteDesign's route validation, and CrossbarTraversal::connName.
// Called by RouteEndpoints::connNames() and CrossbarTraversal::connName().
const std::vector<CBConnName> *
CrossbarTraversal::connNames(const CBType &type, CBNodeNameType from_type,
                      int from_value, CBNodeNameType to_type, int to_value)
{
    if (from_value < 0 || from_value >= CB_MAX_NODES || to_value < 0 ||
        to_value >= CB_MAX_NODES)
    {
        return nullptr;
    }

    CBConnNameKey key{
        static_cast<uint16_t>(from_type), static_cast<uint16_t>(from_value),
        static_cast<uint16_t>(to_type), static_cast<uint16_t>(to_value)};
    auto it = type.conn_names.find(key);
    return it == type.conn_names.end() ? nullptr : &it->second;
}

// Read the loaded SRC candidates reachable from a typed Crossbar node.
// Called by RouteEndpoints::srcNodes(), CrossbarTraversal::orderedSrcNodes(), and localSearch(), with calls in fanout_gap_replay.cpp.
const std::vector<uint16_t> *CrossbarTraversal::srcNodes(const CBType &type,
                                                  CBNodeNameType from_type,
                                                  int from_value)
{
    if (from_type == CB_NODE_LOCAL)
        return localSearchOutputs(type, from_value);

    if (from_value < 0 || from_value >= CB_MAX_NODES)
    {
        return nullptr;
    }

    CBNodeNameKey key{static_cast<uint16_t>(from_type),
                      static_cast<uint16_t>(from_value)};
    auto it = type.outgoing_srcs.find(key);
    return it == type.outgoing_srcs.end() ? nullptr : &it->second;
}

bool hasLocalInputEntry(const fpga::CBType &cb, int pin)
{
    NodeMask visited_joints;
    return localSearch(cb, LocalSearchDirection::input, LocalArcPath{CB_NODE_LOCAL, pin},
        [&](const LocalArcPath &path)
        {
            if (!path.parent)
                return SearchStep::expand;
            if (path.type == CB_NODE_LOCAL && path.node != pin)
                return SearchStep::done;
            if (path.type != CB_NODE_JOINT || visited_joints.testBit(path.node))
                return SearchStep::stop;
            visited_joints.setBit(path.node);
            return SearchStep::expand;
        });
}
// Find a distinct LOCAL predecessor through a directed chain of JOINTs, visiting each JOINT once.
// Called by routeTileHasIncomingForLocalNodes(), supportsLocalNodes() and checkLocalFanoutChain().

// Check input reachability from resolved DSTs and optionally collect one path's JOINTs.
// Called by mandatoryInputJoints() to shortlist and verify reservations.
// Each incoming DST has its own arcs and only the successful path supplies the JOINTs.
static bool findInputPath(const CBType& cb, int local, const NodeMask& incoming_dsts,
                   int excluded_joint, NodeMask* path_joints = nullptr)
{
    std::array<NodeMask, CB_NODE_DST + 1> visited;
    return incoming_dsts.for_each_set_bit([&](int dst) {
        return pnr::localSearch(cb, pnr::LocalSearchDirection::output, {CB_NODE_DST, dst},
            [&](const pnr::LocalArcPath& path) {
                if ((path.type == CB_NODE_JOINT && path.node == excluded_joint) ||
                    visited[path.type].testBit(path.node))
                    return pnr::SearchStep::stop;
                visited[path.type].setBit(path.node);
                if (path.type != CB_NODE_LOCAL || path.node != local)
                    return pnr::SearchStep::expand;
                if (path_joints)
                    for (auto* step = path.parent; step; step = step->parent)
                        if (step->type == CB_NODE_JOINT)
                            path_joints->setBit(step->node);
                return pnr::SearchStep::done;
            });
    });
}

// Find JOINTs shared by every physical DST-to-LOCAL path through a Crossbar.
// Called by mandatoryInputJointsForTile() for each mapped external input LOCAL.
NodeMask mandatoryInputJoints(const CBType& cb_type, int local, const NodeMask& incoming_dsts)
{
    const_cast<CBType&>(cb_type).ensureDerivedMasks();
    NodeMask candidates;
    bool first_path = true;
    NodeMask direct_to_local = cb_type.local_reachable_joints.get(local).nodes;
    auto include_path = [&](NodeMask path_joints) {
        candidates = first_path ? path_joints : (candidates & path_joints);
        first_path = false;
    };
    const auto& physical_dsts = incoming_dsts == NodeMask{} ? cb_type.valid_dst_nodes : incoming_dsts;
    NodeMask reachable_dsts = cb_type.dsts_reaching_local.get(local).nodes & physical_dsts;
    reachable_dsts.for_each_set_bit([&](int dst) {
        if ((cb_type.dst_local.get(dst).nodes & (NodeMask{0,1} << local)) != NodeMask{}) {
            include_path({});
            return true;
        }
        NodeMask first_joints = cb_type.dst_joint.get(dst).nodes;
        (first_joints & direct_to_local).for_each_set_bit([&](int joint) {
            include_path(NodeMask{0,1} << joint);
            return false;
        });
        first_joints.for_each_set_bit([&](int first_joint) {
            (cb_type.joint_joint.get(first_joint).nodes & direct_to_local).for_each_set_bit([&](int second_joint) {
                include_path((NodeMask{0,1} << first_joint) | (NodeMask{0,1} << second_joint));
                return false;
            });
            return false;
        });
        return candidates == NodeMask{} && !first_path;
    });
    // Any compact path limits the candidates to its own JOINTs. Only a
    // complete walk can prove that none of the longer paths avoids a JOINT.
    if (first_path)
        findInputPath(cb_type, local, physical_dsts, -1, &candidates);

    NodeMask mandatory;
    candidates.for_each_set_bit([&](int joint) {
        if (!findInputPath(cb_type, local, physical_dsts, joint))
            mandatory.setBit(joint);
        return false;
    });
    return mandatory;
}

// Choose the first free compact path to a specific SRC in direct, one- and two-JOINT order.
// Called by CBType::canJump() and localSearch().
// Every first JOINT has its own mask of possible second JOINTs.
static std::optional<LocalPath> localSearch(CBType &type, int dst, int src, const NodeMask &blocked)
{
    type.ensureDerivedMasks();
    if (type.dst_src.get(dst).nodes.testBit(src))
        return LocalPath{};
    const NodeMask ends = type.src_reachable_joints.get(src).nodes & ~blocked;
    if (ends == NodeMask{})
        return std::nullopt;
    const NodeMask starts = type.dst_joint.get(dst).nodes & ~blocked;
    if (const int joint = (starts & ends).firstSetBit(); joint >= 0)
        return LocalPath{joint};
    std::optional<LocalPath> path;
    starts.for_each_set_bit([&](int first)
    {
        const int second = (type.joint_joint.get(first).nodes & ends).firstSetBit();
        if (second < 0)
            return false;
        path = LocalPath{second, first};
        return true;
    });
    return path;
}

static std::optional<LocalPath> localSearch(CBType &type, CBNodeNameType kind,
                                             int node, int src, const NodeMask &blocked)
{
    if (kind == CB_NODE_LOCAL)
        return localSearch(type, LocalSearchDirection::output, node, src, blocked);
    if (kind == CB_NODE_DST)
        return localSearch(type, node, src, blocked);
    if (kind != CB_NODE_JOINT)
        return std::nullopt;
    type.ensureDerivedMasks();
    if (type.joint_src.get(node).nodes.testBit(src))
        return LocalPath{};
    const auto &ends = type.src_reachable_joints.get(src).nodes;
    const int joint = (type.joint_joint.get(node).nodes & ends & ~blocked).firstSetBit();
    if (joint < 0)
        return std::nullopt;
    return LocalPath{joint};
}
// Resolve the compact path to one SRC under the current JOINT exclusions.
// Called by selectJointToSrc() and localSearch().

static std::optional<LocalPath> localSearch(const Tile &tile, CBNodeNameType kind, int node,
                                             int src, const NodeMask &rejected, bool allow_occupied)
{
    const auto &busy = tile.cb.joint_busy.nodes;
    auto path = localSearch(*tile.cb_type, kind, node, src, busy | rejected);
    if (!path && allow_occupied && busy != NodeMask{})
        path = localSearch(*tile.cb_type, kind, node, src, rejected);
    return path;
}
// Prefer a free path and allow only untried occupied JOINTs in a replacement proof.
// Called by selectPreferredJointToSrc() and the ordered Takeoff localSearch().

bool localSearch(const Tile &tile, CBNodeNameType kind, int node,
                 const NodeMask &excluded_srcs, absl::FunctionRef<int(const NodeMask &)> next,
                 absl::FunctionRef<TakeoffDecision(int, LocalPath)> visit,
                 const NodeMask &reserved_joints)
{
    if (!tile.cb_type || node < 0 || node >= CB_MAX_NODES)
        return false;
    tile.cb_type->ensureDerivedMasks();
    const auto *connected = CrossbarTraversal::srcNodes(*tile.cb_type, kind, node);
    if (!connected)
        return false;
    NodeMask remaining;
    for (int src : *connected)
        remaining.setBit(src);
    remaining &= ~excluded_srcs;
    NodeMask rejected = reserved_joints;
    for (int src; (src = next(remaining)) >= 0 && remaining.testBit(src);)
    {
        remaining.clearBit(src);
        const auto path = localSearch(tile, kind, node, src, rejected, true);
        if (!path)
            continue;
        const auto &busy = tile.cb.joint_busy.nodes;
        const bool occupied = path->joint >= 0 && busy.testBit(path->joint);
        const bool occupied2 = path->joint2 >= 0 && busy.testBit(path->joint2);
        const auto decision = visit(src, *path);
        if (decision == TakeoffDecision::accept)
            return true;
        if (decision == TakeoffDecision::reject)
        {
            if (occupied)
                rejected.setBit(path->joint);
            if (occupied2)
                rejected.setBit(path->joint2);
        }
    }
    return false;
}
// Consume each SRC once and exclude busy JOINTs only after a failed replacement proof.
// Called by fastSearch() for placement and preemption.
// Sparse exits need angle ranking and a separate callback result for each attempted path.

int selectJointToSrc(const Tile &tile, CBNodeNameType from_type, int from_node,
                     int src, int *joint2, bool free_joints_only)
{
    if (!tile.cb_type)
        return -2;
    const auto path = localSearch(*tile.cb_type, from_type, from_node, src,
                                  free_joints_only ? tile.cb.joint_busy.nodes : NodeMask{});
    if (joint2)
        *joint2 = path ? path->joint2 : -1;
    return path ? path->joint : -2;
}
// Select exact JOINTs before a Takeoff or transit jump to an SRC.
// Called by dumpBackwardTerminalReport() and routeBackwardToTakeoff().

// Build inverse Crossbar masks for callers that construct numeric topology explicitly.
// Called by RouteEndpoints::prepareBackwardTrace() and the angle and stack regressions.
BackwardCrossbarMasks CrossbarTraversal::backwardMasks(const CBType &type)
{
    return type.buildBackwardMasks();
}

// Visit direct CB arcs in typed numeric order until a candidate is accepted.
// Called by localSearch(), visitLocalPath() and route validation tests.
bool CrossbarTraversal::visitSuccessors(
    const fpga::CBType &cb, fpga::CBNodeNameType kind, int id,
    absl::FunctionRef<bool(fpga::CBNodeNameType, int)> visit)
{
    if (id < 0 || id >= CB_MAX_NODES)
        return false;
    auto mask = [&](const NodeMask &bits, fpga::CBNodeNameType type)
    {
        return forEachSearchNode(cb, type, bits, [&](int node) { return visit(type, node); });
    };

    switch (kind)
    {
    case CB_NODE_LOCAL:
        return mask(cb.local_src[id].nodes, CB_NODE_SRC) ||
               mask(cb.local_joint[id].nodes, CB_NODE_JOINT) ||
               mask(cb.local_local[id].nodes, CB_NODE_LOCAL);
    case CB_NODE_DST:
        return mask(cb.dst_src[id].nodes, CB_NODE_SRC) ||
               mask(cb.dst_joint[id].nodes, CB_NODE_JOINT) ||
               mask(cb.dst_local[id].nodes, CB_NODE_LOCAL);
    case CB_NODE_JOINT:
        return mask(cb.joint_src[id].nodes, CB_NODE_SRC) ||
               mask(cb.joint_joint[id].nodes, CB_NODE_JOINT) ||
               mask(cb.joint_local[id].nodes, CB_NODE_LOCAL);
    case CB_NODE_SRC:
        return mask(cb.src_joint[id].nodes, CB_NODE_JOINT);
    case CB_NODE_JUMP:
        break;
    }

    return false;
}

// Check the output LOCAL can reach a resolved SRC through the Crossbar topology.
// Called by RouteDesign::routePlacedConnection(), anyRoutableOutputCandidate() and supportsOutputLocalNodes().
bool isRoutableOutputLocal(const fpga::Tile &tile, int local)
{
    using namespace fpga;
    if (!tile.cb_type || local < 0 || local >= CB_MAX_NODES)
        return false;
    const auto &crossbar = *tile.cb_type;
    if (localSearchOutputs(crossbar, local))
        return true;

    std::array<NodeMask, CB_NODE_DST + 1> visited;
    return localSearch(crossbar, LocalSearchDirection::output, CB_NODE_LOCAL, local,
        [&](CBNodeNameType kind, int node)
        {
            if (visited[kind].testBit(node))
                return SearchStep::stop;
            visited[kind].setBit(node);
            return kind == CB_NODE_SRC && !crossbar.dst_by_src.get(node).empty()
                ? SearchStep::done : SearchStep::expand;
        });
}

// Visit every directed predecessor inside the Crossbar, stopping on acceptance.
// Called by localSearch(), visitLocalPath() and markJointDstDeadend().
// Each ordered predecessor carries a distinct typed node and has its own lease.
bool CrossbarTraversal::predecessors(
    const CBType &cb, CBNodeNameType kind, int id,
    absl::FunctionRef<bool(CBNodeNameType, int)> visit,
    const NodeMask &excluded_joints)
{
    if (id < 0 || id >= CB_MAX_NODES)
        return false;
    if (const auto &backward = cb.backward_masks; backward && cb.derived_masks_valid)
    {
        const auto &rows = backward->ordered_predecessors;
        const auto found = rows.find((int(kind) << 12) | id);
        if (found == rows.end())
            return false;
        for (const uint16_t entry : found->second)
        {
            const auto type = static_cast<CBNodeNameType>(entry >> 12);
            const int node = entry & (CB_MAX_NODES - 1);
            if ((type != CB_NODE_JOINT || !excluded_joints.testBit(node)) && visit(type, node))
                return true;
        }
        return false;
    }

    auto from = [&](const CBType::StateTable &table, CBNodeNameType type)
    {
        for (const auto &[node, row] : table.values)
            if ((type != CB_NODE_JOINT || !excluded_joints.testBit(node)) &&
                row.nodes.testBit(id) && visit(type, node))
                return true;
        return false;
    };

    switch (kind)
    {
    case CB_NODE_SRC:
        return from(cb.dst_src, CB_NODE_DST) ||
               from(cb.local_src, CB_NODE_LOCAL) ||
               from(cb.joint_src, CB_NODE_JOINT);
    case CB_NODE_LOCAL:
        return from(cb.dst_local, CB_NODE_DST) ||
               from(cb.joint_local,
                    CB_NODE_JOINT) ||
               from(cb.local_local, CB_NODE_LOCAL);
    case CB_NODE_JOINT:
        return from(cb.dst_joint, CB_NODE_DST) ||
               from(cb.joint_joint,
                    CB_NODE_JOINT) ||
               from(cb.local_joint, CB_NODE_LOCAL) ||
               from(cb.src_joint, CB_NODE_SRC);
    case CB_NODE_DST:
    case CB_NODE_JUMP:
        return false;
    }

    return false;
}

namespace
{
int transitWordCount(const CBType &type)
{
    const auto &internal = type.bank_node_ids[0];
    if (!type.derived_masks_valid || !type.node_banks_valid || internal.empty() ||
        (type.size != 0 && (type.first_joint_num == 0 || internal.size() == NodeMask1024::bit_count)))
        return NodeMask::words_count;
    // Bank IDs are sorted within each type. A small bank with a zero split
    // contains only one type, including the case of exactly 256 LOCALs.
    int last = internal.back();
    if (type.first_joint_num != 0)
        last = std::max(last, int(internal[type.first_joint_num - 1]));
    return last / 128 + 1;
}
// Bound sparse masks by the largest LOCAL or JOINT ID in the complete Crossbar banks.
// Called by both localSearch() transit scans and freeTransitSources().
}

bool localSearch(const CBType& crossbar, const NodeMask& roots,
                       const NodeMask& targets, absl::FunctionRef<bool(bool, int)> available,
                       NodeMask* path_joints)
{
    const int words = transitWordCount(crossbar);
    NodeMask visited_locals, visited_joints;
    const auto walk = [&](auto& next, bool joint, int node) -> bool {
        auto& visited = joint ? visited_joints : visited_locals;
        if (visited.testBit(node)) return false;
        visited.setBit(node);
        if ((joint || !roots.testBit(node)) && !available(joint, node)) return false;
        if (!joint && targets.testBit(node)) return true;

        const auto visit = [&](bool next_joint, const NodeMask& nodes) {
            for (int word = 0; word < words; ++word)
                if (nodes.for_each_set_bit128(nodes.words[word], word * 128,
                        [&](int id) { return next(next, next_joint, id); }))
                    return true;
            return false;
        };
        // Visit only words that can contain internal nodes in this Crossbar.
        // Called by walk() for both LOCAL and JOINT successors.
        // Each successor has an independent lease and a different recursive continuation.
        if (!visit(false, joint ? crossbar.joint_local[node].nodes : crossbar.local_local[node].nodes)
            && !visit(true, joint ? crossbar.joint_joint[node].nodes : crossbar.local_joint[node].nodes))
            return false;
        if (joint && path_joints) path_joints->setBit(node);
        return true;
    };
    return roots.for_each_set_bit([&](int root) { return walk(walk, false, root); });
}
// Find one local path from a Const root to any mapped input and optionally record its JOINTs.
// Called by mandatoryConstantInputJoints() and constantInputPathAvailable().
// Each recursive edge can change the node type and is checked against the permitted leases.

// Enumerate every adjacent Crossbar node without imposing a mesh direction.
// Called by localSearch(), the Moving connection trace, retained Landing probes and clock routing.
bool localSearch(const CBType &type, LocalSearchDirection direction, LocalEndpointNode from,
                 absl::FunctionRef<bool(CBNodeNameType, int)> visit, bool locals_first)
{
    if (locals_first && direction == LocalSearchDirection::output && from.type != CB_NODE_SRC)
    {
        const auto links = forwardSearchMasks(type, from.type, from.value);
        const auto offer = [&](CBNodeNameType kind, const NodeMask &mask)
        {
            return forEachSearchNode(type, kind, mask, [&](int id) { return visit(kind, id); });
        };
        return offer(CB_NODE_LOCAL, links.locals) || offer(CB_NODE_JOINT, links.joints) ||
               offer(CB_NODE_SRC, links.sources);
    }
    return direction == LocalSearchDirection::output
        ? CrossbarTraversal::visitSuccessors(type, from.type, from.value, visit)
        : CrossbarTraversal::predecessors(type, from.type, from.value, visit);
}

// Follow directed arcs while keeping the complete current path available to the caller.
// Called by localSearch(), placement reservation checks, preemption and terminal depth measurement.
bool localSearch(const CBType &type, LocalSearchDirection direction, const LocalArcPath &root,
                 absl::FunctionRef<SearchStep(const LocalArcPath &)> enter,
                 absl::FunctionRef<bool(const LocalArcPath &)> exhausted)
{
    const auto step = enter(root);
    if (step != SearchStep::expand)
        return step == SearchStep::done;
    const auto follow = [&](CBNodeNameType next, int id)
    {
        return localSearch(type, direction, {next, id, &root}, enter, exhausted);
    };
    return localSearch(type, direction, {root.type, root.node}, follow) || exhausted(root);
}

// Traverse a Crossbar component without restricting the direction of the next JUMP.
// Called by placement, preemption and trace reachability checks and recursively for adjacent nodes.
bool localSearch(const CBType &type, LocalSearchDirection direction, CBNodeNameType kind, int node,
                 absl::FunctionRef<SearchStep(CBNodeNameType, int)> enter,
                 absl::FunctionRef<bool(CBNodeNameType, int)> exhausted)
{
    return localSearch(type, direction, {kind, node},
        [&](const LocalArcPath &path) { return enter(path.type, path.node); },
        [&](const LocalArcPath &path) { return exhausted(path.type, path.node); });
}

// Borrow the three direct-connectivity masks for this arrival node.
// Called by TraceRouteForward::fastSearch() and fastSearch(), with calls in angle_priority.cpp.
ForwardSearchMasks forwardSearchMasks(const fpga::CBType &type,
                                      fpga::CBNodeNameType arrival, int node)
{
    static const NodeMask empty;
    switch (arrival)
    {
    case fpga::CB_NODE_DST:
        return {type.dst_src.get(node).nodes, type.dst_local.get(node).nodes,
                type.dst_joint.get(node).nodes};
    case fpga::CB_NODE_LOCAL:
        return {type.local_src.get(node).nodes, type.local_local.get(node).nodes,
                type.local_joint.get(node).nodes};
    case fpga::CB_NODE_JOINT:
        return {type.joint_src.get(node).nodes, type.joint_local.get(node).nodes,
                type.joint_joint.get(node).nodes};
    default:
        return {empty, empty, empty};
    }

}

namespace
{
using namespace fpga;

struct TransitNode
{
    CrossbarPath path;
    size_t parent;
};
using TransitNodes = absl::InlinedVector<TransitNode, 8>;
// Each populated exit mask word needs at most 128 predecessor indices.
struct ExitParents
{
    std::array<uint8_t, NodeMask::words_count> blocks{};
    absl::InlinedVector<std::array<uint16_t, 128>, 1> indices;

    void record(const NodeMask &row, NodeMask &exits, size_t parent)
    {
        static_assert(2 * NodeMask::bit_count <= UINT16_MAX && NodeMask::words_count <= UINT8_MAX);
        for (int word = 0; word < NodeMask::words_count; ++word)
        {
            const auto added = row.words[word] & ~exits.words[word];
            if (!added)
                continue;
            exits.words[word] |= added;
            if (!blocks[word])
            {
                indices.emplace_back();
                blocks[word] = indices.size();
            }
            auto &block = indices[blocks[word] - 1];
            row.for_each_set_bit128(added, 0, [&](int bit)
            {
                block[bit] = parent;
                return false;
            });
        }
    }
    // Record the first path to each new exit without allocating for unused node ranges.
    // Called by tryJoint() on each reachable LOCAL or JOINT.
    // Set bits identify distinct array entries that need the current predecessor.

    size_t at(int node) const
    {
        return indices[blocks[node / 128] - 1][node % 128];
    }
    // Resolve a selected exit to its first predecessor in constant time.
    // Called by visitTransitPaths() for exits in the discovered mask.
};
constexpr size_t no_parent = std::numeric_limits<size_t>::max();

void appendTransitNodes(TransitNodes &nodes, const ForwardSearchMasks &links,
                        NodeMask &locals, NodeMask &joints, int words, size_t parent,
                        size_t level)
{
    const auto append = [&](CBNodeNameType kind, const NodeMask &row, NodeMask &seen)
    {
        for (int word = 0; word < words; ++word)
        {
            const auto fresh = row.words[word] & ~seen.words[word];
            if (!fresh)
                continue;
            seen.words[word] |= fresh;
            row.for_each_set_bit128(fresh, word * 128, [&](int node)
            {
                nodes.push_back({{{kind, node}, nullptr, level}, parent});
                return false;
            });
        }
    };
    // Consume each eligible LOCAL or JOINT in the first layer that reaches it.
    // Called for the two internal rows by appendTransitNodes().
    // Each set bit needs its own path record for the eventual callback.
    append(CB_NODE_LOCAL, links.locals, locals);
    append(CB_NODE_JOINT, links.joints, joints);
}
// Add each internal node at most once and keep its predecessor index stable across growth.
// Called by reachableTransitExits() and tryJoint().

void tryJoint(TransitNodes &nodes, size_t first, NodeMask &locals, NodeMask &joints,
              int words, NodeMask &exits, ExitParents *parents,
              absl::FunctionRef<ForwardSearchMasks(CBNodeNameType, int)> adjacency,
              absl::FunctionRef<bool()> stopped)
{
    if (!routeSearchHasStackRoom())
        return;
    const size_t end = nodes.size();
    for (size_t index = first; index < end; ++index)
    {
        // The first node also checks cancellation on entry to this depth.
        if (stopped())
            return;
        const auto bridge = nodes[index].path.bridge;
        const auto row = adjacency(bridge.type, bridge.node);
        if (parents)
            parents->record(row.sources, exits, index);
        else
            exits |= row.sources;
        appendTransitNodes(nodes, row, locals, joints, words, index, nodes[index].path.depth + 1);
    }
    if (nodes.size() > end)
        tryJoint(nodes, end, locals, joints, words, exits, parents, adjacency, stopped);
}
// Expand one depth at a time so a longer path cannot claim a node before a shorter path.
// Called by reachableTransitExits() and recursively for the next layer.
// Each newly reached node has its own adjacency row and each exit needs one predecessor.

NodeMask reachableTransitExits(const ForwardSearchMasks &links, int words,
                               const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                               absl::FunctionRef<ForwardSearchMasks(CBNodeNameType, int)> adjacency,
                               absl::FunctionRef<bool()> stopped,
                               TransitNodes &nodes, ExitParents *parents)
{
    NodeMask locals = blocked_locals, joints = blocked_joints, exits = links.sources;
    appendTransitNodes(nodes, links, locals, joints, words, no_parent, 1);
    if (!nodes.empty())
        tryJoint(nodes, 0, locals, joints, words, exits, parents, adjacency, stopped);
    return exits;
}
// Keep one discovery mask per internal node type for this Crossbar scan.
// Called by visitTransitPaths() and freeTransitSources().

// Test whether a Crossbar row contains an unblocked internal node.
// Called by visitTransitPaths() and localBackwardSearch() before scanning internal chains.
// Each word covers a separate range of node IDs and can end the scan early.
bool hasUnblockedTransit(const NodeMask &links, const NodeMask &blocked, int words)
{
    for (int word = 0; word < words; ++word)
        if (links.words[word] & ~blocked.words[word])
            return true;
    return false;
}

// Try all direct exits first, then walk the internal chains to remaining exits.
// Called by the forward localSearch() overload.
// Each exit has its own downstream routing attempt, whose result controls backtracking.
bool visitTransitPaths(const ForwardSearchMasks &links, int words,
                       const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                       absl::FunctionRef<ForwardSearchMasks(CBNodeNameType, int)> adjacency,
                       absl::FunctionRef<int(const NodeMask &, bool)> next,
                       absl::FunctionRef<bool(int, const CrossbarPath *)> visit,
                       absl::FunctionRef<bool()> stopped, CrossbarTransit transit,
                       std::optional<absl::FunctionRef<bool(int)>> allow_bridged_exit,
                       LocalSearchDepth depth)
{
    if (transit != CrossbarTransit::bridged)
    {
        NodeMask direct = links.sources;
        for (int node; !stopped() && (node = next(direct, false)) >= 0;)
        {
            if (!direct.testBit(node))
                break;
            direct.clearBit(node);
            if (visit(node, nullptr))
                return true;
        }
    }
    if (transit == CrossbarTransit::direct || stopped() ||
        !(hasUnblockedTransit(links.locals, blocked_locals, words) ||
          hasUnblockedTransit(links.joints, blocked_joints, words)))
        return false;

    if (!depth.allows(1))
        return false;
    TransitNodes nodes;
    ExitParents parents;
    NodeMask endpoints = reachableTransitExits(links, words, blocked_locals, blocked_joints,
                                              adjacency, stopped, nodes, &parents) & ~links.sources;
    // Only link pointers after the last possible reallocation.
    for (auto &node : nodes)
        if (node.parent != no_parent)
            node.path.previous = &nodes[node.parent].path;
    for (int node; !stopped() && (node = next(endpoints, true)) >= 0;)
    {
        if (!endpoints.testBit(node))
            break;
        endpoints.clearBit(node);
        if (allow_bridged_exit && !(*allow_bridged_exit)(node))
            continue;
        // Only an eligible exit beyond STEP warrants another depth pass.
        const auto &path = nodes[parents.at(node)].path;
        if (depth.allows(path.depth) && visit(node, &path))
            return true;
    }
    return false;
}
// A rejected SRC advances the angle cursor without trying another chain to that exit.
// Called by localSearch() for forward transit.
// Ordered exits have separate downstream callbacks that cannot be combined by a mask.

} // namespace

bool localBackwardSearch(const fpga::CBType &type, const BackwardCrossbarMasks &reverse, int src, int dst,
                         const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                         absl::FunctionRef<bool(int, const CrossbarPath *)> visit,
                         absl::FunctionRef<bool()> stopped, LocalSearchDepth depth)
{
    const int words = type.backward_masks.get() == &reverse ? transitWordCount(type) : NodeMask::words_count;
    const auto &dst_locals = type.dst_local.get(dst).nodes;
    const auto &dst_joints = type.dst_joint.get(dst).nodes;
    if (!hasUnblockedTransit(dst_locals, blocked_locals, words) &&
        !hasUnblockedTransit(dst_joints, blocked_joints, words))
        return false;
    NodeMask seen_locals, seen_joints;
    std::optional<bool> decision;
    // Only an incomplete subtree needs a depth. Completed and active relays use one bit.
    std::unordered_map<int, size_t> limited_at;
    const auto descend = [&](const auto &self, const NodeMask &locals, const NodeMask &joints,
                             const NodeMask *prior_locals, const NodeMask *prior_joints,
                             const CrossbarPath *parent, bool &limited) -> bool
    {
        if (!routeSearchHasStackRoom())
            return false;
        const size_t level = parent ? parent->depth + 1 : 1;
        const auto each_relay = [&](auto &&follow)
        {
            for (auto kind : {CB_NODE_LOCAL, CB_NODE_JOINT})
            {
                const bool local = kind == CB_NODE_LOCAL;
                const auto &row = local ? locals : joints;
                const auto &blocked = local ? blocked_locals : blocked_joints;
                auto &seen = local ? seen_locals : seen_joints;
                const auto *prior = local ? prior_locals : prior_joints;
                for (int node = row.firstSetBit(); node >= 0; node = row.nextSetBit(node + 1))
                {
                    // The parent can take this relay directly, saving one level of STEP.
                    if (blocked.testBit(node) || seen.testBit(node) || (prior && prior->testBit(node)))
                        continue;
                    const int key = node + (local ? 0 : CB_MAX_NODES);
                    if (!limited_at.empty())
                    {
                        const auto previous = limited_at.find(key);
                        if (previous != limited_at.end() && previous->second <= level)
                        {
                            limited = true;
                            continue;
                        }
                    }
                    if (!depth.allows(level))
                    {
                        limited = true;
                        return false;
                    }
                    if (follow(CrossbarBridge{kind, node}, seen, key))
                        return true;
                }
            }
            return false;
        };
        // Borrow the current JOINT and LOCAL rows and skip blocked or exhausted relays.
        // Called by descend() to try adjacent relays before extending their paths.
        // The two node types have independent numbering, occupancy and outgoing arcs.
        const auto finish = [&](const NodeMask &from_locals, const NodeMask &from_joints,
                                const CrossbarPath *tail)
        {
            for (auto kind : {CB_NODE_LOCAL, CB_NODE_JOINT})
            {
                const bool local = kind == CB_NODE_LOCAL;
                const auto &from = local ? from_locals : from_joints;
                const auto &to = local ? dst_locals : dst_joints;
                const auto &blocked = local ? blocked_locals : blocked_joints;
                const auto &seen = local ? seen_locals : seen_joints;
                for (int word = 0; word < words; ++word)
                {
                    const auto common = from.words[word] & to.words[word] &
                                        ~(blocked.words[word] | seen.words[word]);
                    if (!common)
                        continue;
                    const CrossbarPath path{{kind, word * 128 + NodeMask::ctz128(common)}, tail};
                    if (depth.allows(path.depth))
                        decision = visit(dst, &path);
                    else
                        limited = true;
                    return true;
                }
            }
            return false;
        };
        // Match an available predecessor directly to the chosen DST.
        // Called at entry and on each adjacent relay before going deeper.
        // The first shared bit in the two independent node spaces selects the actual relay.
        if (finish(locals, joints, parent))
            return decision.has_value();
        if (each_relay([&](CrossbarBridge relay, NodeMask &, int)
        {
            const bool local = relay.type == CB_NODE_LOCAL;
            const auto &next_locals = local ? reverse.local_locals : reverse.joint_locals;
            const auto &next_joints = local ? reverse.local_joints : reverse.joint_joints;
            const CrossbarPath path{relay, parent, level};
            return finish(next_locals.get(relay.node).nodes, next_joints.get(relay.node).nodes, &path);
        }))
            return decision.has_value();
        return each_relay([&](CrossbarBridge relay, NodeMask &seen, int key)
        {
            if (stopped())
                return true;
            seen.setBit(relay.node);
            const bool local = relay.type == CB_NODE_LOCAL;
            const auto &next_locals = local ? reverse.local_locals : reverse.joint_locals;
            const auto &next_joints = local ? reverse.local_joints : reverse.joint_joints;
            const CrossbarPath path{relay, parent, level};
            bool child_limited = false;
            if (self(self, next_locals.get(relay.node).nodes, next_joints.get(relay.node).nodes,
                     &locals, &joints, &path, child_limited))
                return true;
            if (child_limited)
            {
                limited = true;
                seen.clearBit(relay.node);
                limited_at[key] = level;
            }
            return false;
        });
    };
    // Keep one relay on the stack until its entire continuation returns.
    // Called by localBackwardSearch() and recursively for the next JOINT or LOCAL.
    // Each reverse row has different predecessors and each callback can end the search.
    bool limited = false;
    descend(descend, reverse.source_locals.get(src).nodes, reverse.source_joints.get(src).nodes,
            nullptr, nullptr, nullptr, limited);
    return decision.value_or(false);
}
// Walk incoming arcs from the SRC without materializing reachable exits or paths.
// Called by visitBackwardTransit().

bool localSearch(const CBType &type, CBNodeNameType arrival_type, int arrival,
                 const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                 absl::FunctionRef<int(const NodeMask &, bool)> next,
                 absl::FunctionRef<bool(int, const CrossbarPath *)> visit,
                 absl::FunctionRef<bool()> stopped, CrossbarTransit transit,
                 std::optional<absl::FunctionRef<bool(int)>> allow_bridged_exit, LocalSearchDepth depth)
{
    if (arrival_type == CB_NODE_SRC)
        return transit != CrossbarTransit::bridged && !stopped() && visit(arrival, nullptr);
    const auto adjacency = [&](CBNodeNameType kind, int node) -> ForwardSearchMasks
    {
        return forwardSearchMasks(type, kind, node);
    };
    // Resolve a row of directed arcs without applying the JUMP order.
    // Called by localSearch() and tryJoint() for each internal node.
    NodeMask locals = blocked_locals, joints = blocked_joints;
    if (arrival_type == CB_NODE_LOCAL)
        locals.setBit(arrival);
    else if (arrival_type == CB_NODE_JOINT)
        joints.setBit(arrival);
    const int words = transitWordCount(type);
    return visitTransitPaths(adjacency(arrival_type, arrival), words, locals, joints,
                             adjacency, next, visit, stopped, transit, allow_bridged_exit, depth);
}
// Select forward SRCs from the live arrival row and its internal paths.
// Called by fastSearch() and fastForwardSearch().

#ifdef SCALEPNR_DEVICE_ROUTE_SEARCH
bool localSearch(fpga::Tile &tile, int src, const fpga::CBState &live,
                 BackwardResolveIndex &index, ActiveReversePath &active_path,
                 RouteSearchBudget &budget, absl::FunctionRef<bool()> stopped,
                 absl::FunctionRef<bool(const LocalNodePath &)> visit, LocalSearchDepth depth)
{
    if (live.src_busy.nodes.testBit(src))
        return false;
    const auto *inputs = index.reverseMasks(*tile.cb_type);
    if (!inputs)
        return false;
    const auto reserved = fpga::packedInputJointReservations(tile);
    // A JOINT reached before any LOCAL cannot offer a DST yet. Once a LOCAL
    // has been traversed it has a different set of usable predecessors.
    std::array<NodeMask, CB_NODE_DST + 1> attempted{};
    NodeMask joints_before_local, sources_before_local;
    // Walk one reverse arc while keeping this frame marked until its visitor returns.
    // Called by localSearch() at the SRC and recursively for each available relay.
    const auto search = [&](const auto &self, const LocalNodePath &current,
                            bool has_local) -> bool
    {
        if (stopped() || !budget.consumeState())
            return false;
        countRouteSearchExpansion(RouteSearchEngine::backward_join);
        const auto visit_node = [&](fpga::CBNodeNameType kind, int node)
        {
            if (kind == fpga::CB_NODE_LOCAL &&
                (live.local_busy.nodes.testBit(node) ||
                 tile.isPinNodeLeased(node) || inputLocalReserved(tile, node)))
                return false;
            if (kind == fpga::CB_NODE_JOINT &&
                (tile.cb.joint_dst_deadend.nodes.testBit(node) ||
                 live.joint_busy.nodes.testBit(node) || reserved.testBit(node)))
                return false;
            if (kind == fpga::CB_NODE_SRC && live.src_busy.nodes.testBit(node))
                return false;
            const LocalNodePath child{{&tile, kind, node}, &current};
            if (kind == fpga::CB_NODE_DST && (!has_local || live.dst_busy.nodes.testBit(node)))
                return false;
            const ActiveReversePath::NodeMark path_node{active_path, tile, kind, node};
            if (!path_node)
                return false;
            auto &seen = !has_local && kind == CB_NODE_JOINT ? joints_before_local :
                         !has_local && kind == CB_NODE_SRC ? sources_before_local : attempted[kind];
            if (seen.testBit(node) || (kind != CB_NODE_DST && !depth.allows(current.size)))
                return false;
            seen.setBit(node);
            if (kind == CB_NODE_DST)
                return visit(child);
            return self(self, child, has_local || kind == fpga::CB_NODE_LOCAL);
        };
        // Follow the inverse arcs with this frame's occupancy and path marks.
        // Called for each reachable predecessor of SRC, LOCAL and JOINT.
        const auto visit_row = [&](fpga::CBNodeNameType kind, const CBType::StateTable &rows)
        {
            return visitSearchNodes(*tile.cb_type, kind, rows.get(current.node.node).nodes,
                [&](int node) { return visit_node(kind, node); });
        };
        // Enumerate the numeric predecessor mask for one node type.
        // Called by the bridge walk for the current typed node.
        bool found = false;
        switch (current.node.type)
        {
        case fpga::CB_NODE_SRC:
            found = visit_row(fpga::CB_NODE_LOCAL, inputs->source_locals) ||
                    visit_row(fpga::CB_NODE_JOINT, inputs->source_joints);
            break;
        case fpga::CB_NODE_LOCAL:
            found = visit_row(fpga::CB_NODE_LOCAL, inputs->local_locals) ||
                    visit_row(fpga::CB_NODE_JOINT, inputs->local_joints) ||
                    visit_row(fpga::CB_NODE_DST, inputs->local_dsts);
            break;
        case fpga::CB_NODE_JOINT:
            found = visit_row(fpga::CB_NODE_LOCAL, inputs->joint_locals) ||
                    visit_row(fpga::CB_NODE_JOINT, inputs->joint_joints) ||
                    visit_row(fpga::CB_NODE_DST, inputs->joint_dsts) ||
                    visit_row(fpga::CB_NODE_SRC, inputs->joint_sources);
            break;
        default:
            break;
        }
        if (!found && budget.states_left && &live == &tile.cb && current.node.type == fpga::CB_NODE_JOINT &&
            !stopped())
            markJointDstDeadend(tile, current.node.node, &index, &budget);
        return found;
    };

    const ActiveReversePath::TileScope tile_path{active_path, tile};
    const ActiveReversePath::NodeMark path_src{active_path, tile, fpga::CB_NODE_SRC, src};
    return path_src && search(search, LocalNodePath{{&tile, fpga::CB_NODE_SRC, src}, nullptr}, false);
}
// Offer each DST once when a reverse chain must contain an intervening LOCAL.
// Called by routeBackwardToTakeoff() after compact predecessors fail.

int selectPreferredJointToSrc(const fpga::Tile &tile, fpga::CBNodeNameType type,
                              int node, int src, int &joint2, bool allow_occupied)
{
    if (!tile.cb_type)
        return -2;
    const auto path = localSearch(tile, type, node, src, {}, allow_occupied);
    joint2 = path ? path->joint2 : -1;
    return path ? path->joint : -2;
}
// Prefer a free path to the selected SRC and retain the original JOINTs for an optional replacement proof.
// Called by reverseFastSearchToAnchor() and canReachLandingSource().

// Try direct SRCs in caller order, then visit JOINTs and LOCALs without a direction filter.
// Called by ForwardJoinSearch::next() for every typed step toward its anchor.
// Each reachable departure can fail on a different continuation in the next Tile.
bool localSearch(const LocalSearchNode &from, absl::FunctionRef<int(const NodeMask &)> next_src,
                 absl::FunctionRef<bool(fpga::CBNodeNameType, int)> follow,
                 absl::FunctionRef<bool()> stopped)
{
    auto &tile = *from.tile;
    const auto &cb = *tile.cb_type;
    const auto masks = forwardSearchMasks(cb, from.type, from.node);
    NodeMask sources = masks.sources & ~tile.cb.src_busy.nodes;
    while (!stopped())
    {
        const int src = next_src(sources);
        if (src < 0 || !sources.testBit(src))
            break;
        sources.clearBit(src);
        if (follow(fpga::CB_NODE_SRC, src))
            return true;
    }
    const auto &joints = from.type == fpga::CB_NODE_SRC ? cb.src_joint.get(from.node).nodes : masks.joints;
    bool joined = false;
    const auto visit = [&](fpga::CBNodeNameType kind, const NodeMask &nodes)
    {
        return visitSearchNodes(cb, kind, nodes, [&](int id)
        {
            if (stopped())
                return true;
            joined = follow(kind, id);
            return joined;
        });
    };
    if (!visit(fpga::CB_NODE_JOINT, joints))
        visit(fpga::CB_NODE_LOCAL, masks.locals);
    return joined;
}

// Find a free relay for an exact DST to SRC connection at the anchor.
// Called by reverseFastSearchToAnchor() and canReachLandingSource().
int findLandingLocalRelay(fpga::Tile &tile, int dst, int src,
                          absl::FunctionRef<bool(int)> already_used)
{
    const auto &cb = *tile.cb_type;
    const auto &locals = cb.dst_local.get(dst).nodes;
    if (locals == NodeMask{})
        return -1;
    return firstSearchNode(cb, fpga::CB_NODE_LOCAL, locals & ~blockedTransitLocals(tile), 0, [&](int local)
    {
        return cb.local_src.get(local).nodes.testBit(src) && !already_used(local);
    });
}

// Test the compact internal paths to one SRC whose JUMP reaches the destination.
// Called by mark_short_arrivals() when only one JUMP remains.
bool canReachLandingSource(fpga::Tile &tile, fpga::CBNodeNameType kind, int node,
                           int src, bool allow_local)
{
    const auto links = forwardSearchMasks(*tile.cb_type, kind, node);
    int second_joint = -1;
    return links.sources.testBit(src) ||
           ((links.joints & ~tile.cb.joint_busy.nodes) != NodeMask{} &&
            selectPreferredJointToSrc(tile, kind, node, src, second_joint, false) != -2) ||
           (allow_local && findLandingLocalRelay(tile, node, src, [](int) { return false; }) >= 0);
}

// Collect free compact departures from this node, allowing LOCAL relays at the anchor.
// Called by hasFreeDstDepartureSrc() and mark_short_arrivals().
// Each intermediate node has its own adjacency mask to add to the reachable set.
NodeMask shortLandingSources(fpga::Tile &tile, fpga::CBNodeNameType kind, int node, bool allow_local)
{
    const auto &crossbar = *tile.cb_type;
    const auto links = forwardSearchMasks(crossbar, kind, node);
    const auto local_relays = allow_local && links.locals != NodeMask{}
        ? links.locals & ~blockedTransitLocals(tile) : NodeMask{};
    NodeMask sources = links.sources;
    if (links.joints != NodeMask{})
    {
        const auto free_joints = ~tile.cb.joint_busy.nodes;
        const NodeMask first_joints = links.joints & free_joints;
        NodeMask last_joints = first_joints;
        first_joints.for_each_set_bit([&](int joint)
        {
            last_joints |= crossbar.joint_joint.get(joint).nodes;
            return false;
        });
        (last_joints & free_joints).for_each_set_bit([&](int joint)
        {
            sources |= crossbar.joint_src.get(joint).nodes;
            return false;
        });
    }
    local_relays.for_each_set_bit([&](int local)
    {
        sources |= crossbar.local_src.get(local).nodes;
        return false;
    });
    return sources & ~tile.cb.src_busy.nodes;
}

bool hasFreeDstDepartureSrc(fpga::Tile &tile, int dst)
{
    const auto &crossbar = *tile.cb_type;
    const auto links = forwardSearchMasks(crossbar, fpga::CB_NODE_DST, dst);
    if ((links.sources & ~tile.cb.src_busy.nodes) != NodeMask{})
        return true;
    const auto sources = shortLandingSources(tile, fpga::CB_NODE_DST, dst, true);
    return sources.for_each_set_bit([&](int src)
    {
        return !crossbar.dst_by_src.get(src).empty();
    });
}
// Check whether a free direct, JOINT or LOCAL departure can reach a resolved SRC.
// Called by reverseFastSearchToAnchor() before starting a reverse approach.
// Each resolved SRC can accept different relays through live Crossbar nodes.

// Exclude live LOCAL leases and mapped input reservations from transit.
// Called by forward and backward tracing, Moving and the free-transit helpers.
// Each packed input contributes a numeric LOCAL in the sparse reservation map.
NodeMask blockedTransitLocals(fpga::Tile &tile)
{
    if (!tile.input_joint_reservations_initialized)
        fpga::packedInputJointReservations(tile);
    NodeMask blocked = tile.cb.local_busy.nodes | tile.pin_state.leased_nodes;
    for (const auto &reservation : tile.input_local_reservations)
        blocked.setBit(reservation.first);
    return blocked;
}

// Discover the distinct free exits from the Fanout's retained arrival.
// Called by countAvailableForkExits() before ranking branch points.
NodeMask freeTransitSources(fpga::Tile &tile, int dst)
{
    auto &type = *tile.cb_type;
    type.ensureDerivedMasks();
    const auto reserved_joints = fpga::packedInputJointReservations(tile);
    TransitNodes nodes;
    return reachableTransitExits(forwardSearchMasks(type, fpga::CB_NODE_DST, dst), transitWordCount(type),
        blockedTransitLocals(tile), tile.cb.joint_busy.nodes | reserved_joints,
        [&](fpga::CBNodeNameType kind, int node) { return forwardSearchMasks(type, kind, node); },
        [] { return false; }, nodes, nullptr) & ~tile.cb.src_busy.nodes;
}

// Keep this intermediate node's lease until the remaining path and physical hop return.
// Called by the trace frames and recursively by withTransitLeases().
bool withTransitLeases(fpga::Tile &tile, const CrossbarPath *path,
                       absl::FunctionRef<bool()> visit)
{
    return withTransitLeases(tile.cb, path, visit);
}
// Keep the intermediate node marks on the live Crossbar through a physical hop.
// Called by TraceRouteForward::fastSearch().

bool withTransitLeases(fpga::CBState &state, const CrossbarPath *path,
                       absl::FunctionRef<bool()> visit)
{
    if (!routeSearchHasStackRoom())
        return false;
    if (!path)
        return visit();
    auto &occupied = path->bridge.type == fpga::CB_NODE_LOCAL
        ? state.local_busy.nodes : state.joint_busy.nodes;
    const int node = path->bridge.node;
    struct IntermediateLease
    {
        NodeMask &occupied;
        int node;
        bool was_leased;

        // Release this node when the recursive hop returns.
        // Called on scope exit from withTransitLeases().
        ~IntermediateLease()
        {
            if (!was_leased)
                occupied.clearBit(node);
        }
    };
    const IntermediateLease lease{occupied, node, occupied.testBit(node)};
    occupied.setBit(node);
    return withTransitLeases(state, path->previous, visit);
}
// Reach a mapped pin by increasing recursion depth within the remaining STEP.
// Called by traceMovingConnection(), RouteDesign::sinkMoving() and RouteDesign::routeOutTry().
bool localSearch(
    fpga::Tile &tile, int local, LocalSearchDirection direction,
    absl::FunctionRef<bool(const LocalSearchNode &)> available,
    absl::FunctionRef<SearchStep(const LocalNodePath &)> visit, LocalSearchDepth depth)
{
    const auto endpoint = direction == LocalSearchDirection::output ? fpga::CB_NODE_SRC : fpga::CB_NODE_DST;
    return localSearch(tile, local, direction, {endpoint, -1}, available, visit, depth,
                       tile.cb.joint_dst_deadend.nodes);
}

bool localSearch(
    fpga::Tile &tile, int local, LocalSearchDirection direction, LocalEndpointNode endpoint,
    absl::FunctionRef<bool(const LocalSearchNode &)> available,
    absl::FunctionRef<SearchStep(const LocalNodePath &)> visit, LocalSearchDepth depth,
    const NodeMask &deadends)
{
    using namespace fpga;
    if (!tile.cb_type || local < 0 || local >= CB_MAX_NODES)
        return false;
    const bool output = direction == LocalSearchDirection::output;
    const auto engine = output ? RouteSearchEngine::forward_join : RouteSearchEngine::backward_join;
    RouteSearchBudget budget{output ? "localSearchForward" : "localSearchBackward"};
    RouteSearchBudget::enterSearch(&budget);
    RouteSearchBudget::ProbeTimer timer;
    std::array<NodeMask, CB_NODE_DST + 1> checked;
    checked[CB_NODE_LOCAL].setBit(local);
    // Each frame keeps the predecessors for exactly one depth alive for its children.
    // Called at the mapped LOCAL and recursively for reachable intermediate nodes.
    // Distinct parents determine the exact wires and leases returned to the visitor.
    const auto descend = [&](const auto &self, std::span<const LocalNodePath> level) -> bool
    {
        if (!routeSearchHasStackRoom())
            return false;
        absl::InlinedVector<LocalNodePath, 8> next;
        for (const auto &path : level)
        {
            if (!budget.consumeState() || InputRepairBudget::stopped() || timer.expired(&budget))
                return false;
            const auto follow = [&](CBNodeNameType kind, int id)
            {
                auto &seen = checked[kind];
                if (seen.testBit(id))
                    return false;
                seen.setBit(id);
                const LocalSearchNode node{&tile, kind, id};
                if (!available(node))
                    return false;
                const LocalNodePath child{node, &path};
                const bool reached = kind == endpoint.type && (endpoint.value < 0 || id == endpoint.value);
                if (reached)
                {
                    countRouteSearchExpansion(engine);
                    const auto action = visit(child);
                    if (action != SearchStep::expand)
                        return action == SearchStep::done;
                }
                if (depth.allows(path.size))
                {
                    if (!reached)
                        countRouteSearchExpansion(engine);
                    next.push_back(child);
                }
                return false;
            };
            // Offer a direct endpoint before descending to another LOCAL or JOINT.
            // Called by predecessor and successor enumeration for this path.
            if (output
                ? CrossbarTraversal::visitSuccessors(*tile.cb_type, path.node.type, path.node.node, follow)
                : CrossbarTraversal::predecessors(*tile.cb_type, path.node.type, path.node.node,
                                                   follow, deadends))
                return true;
        }
        return !next.empty() && self(self, next);
    };
    const LocalNodePath root{{&tile, CB_NODE_LOCAL, local}, nullptr};
    countRouteSearchExpansion(engine);
    const bool accepted = descend(descend, {&root, 1});
    return !RouteSearchBudget::expired(&budget) && accepted;
}
// Visit shorter LOCAL and JOINT paths before a longer path can mark their shared nodes.
// Called by the mapped-pin localSearch() overload and fastForwardSearch().

// Track typed node visits in two independently sized banks for each Tile.
// Created by localSearch() and markJointDstDeadend().
class LocalSearchNodes
{
    // The common single-Crossbar search needs no heap allocation for its active masks.
    const Tile *first_small_tile = nullptr;
    std::array<NodeMask256, 2> first_small_masks{};
    std::unordered_map<const Tile *, std::array<NodeMask256, 2>> small;
    std::unordered_map<const Tile *, std::array<NodeMask1024, 2>> large;
    std::unordered_map<const Tile *, std::unordered_set<uint64_t>> sparse;

public:
    using Banks = std::array<__uint128_t *, 2>;

    // Get stable mask storage for the Tile's two banks.
    // Called by localSearch(), visitLocalPath() and markJointDstDeadend().
    Banks banks(Tile &tile)
    {
        auto &type = *tile.cb_type;
        if (!type.node_banks_valid) type.rebuildNodeBanks();
        if (type.size == 0)
        {
            if (!first_small_tile)
                first_small_tile = &tile;
            auto &masks = first_small_tile == &tile ? first_small_masks : small[&tile];
            return {masks[0].words.data(), masks[1].words.data()};
        }
        auto &masks = large[&tile];
        return {masks[0].words.data(), masks[1].words.data()};
    }

    // Visit an exact typed node once along a path or across a whole predecessor component.
    // Called by localSearch(), visitLocalPath() and markJointDstDeadend().
    template<bool ClearOnReturn = true, typename Visit>
    bool visit(const LocalSearchNode &node, const Banks &masks, Visit &&then, const bool *keep = nullptr)
    {
        const int index = node.tile->cb_type->bankNodeNumber(node.type, node.node);
        if (index < 0)
        {
            // Old replay fixtures can introduce nodes outside the declared topology.
            auto &legacy = sparse[node.tile];
            const auto key = (uint64_t(node.type) << 32) | uint32_t(node.node);
            if (!legacy.insert(key).second) return false;
            const bool found = then();
            if constexpr (ClearOnReturn)
                if (!keep || !*keep) legacy.erase(key);
            return found;
        }
        const bool jump = node.type == CB_NODE_SRC || node.type == CB_NODE_DST;
        auto &word = masks[jump][index / 128];
        const auto bit = __uint128_t{1} << (index % 128);
        if (word & bit) return false;
        word |= bit;
        const bool found = then();
        if constexpr (ClearOnReturn)
            if (!keep || !*keep) word &= ~bit;
        return found;
    }
    // Leave an admitted node marked for the scan and release temporary marks on return.
    // Called by localSearch(), visitLocalPath() and markJointDstDeadend().
};

// Mark a JOINT only after ruling out all usable incoming paths.
// Called by visitLocalPath(), TraceRouteBackward and RouteEndpoints.
void markJointDstDeadend(Tile &tile, int joint, const BackwardResolveIndex *index,
                        RouteSearchBudget *budget, const NodeMask *reserved_joints,
                        uint8_t typed_visits)
{
    auto &deadends = tile.cb.joint_dst_deadend.nodes;
    if (!index || deadends.testBit(joint) || RouteSearchBudget::expired(budget))
        return;
    if (!index->completeTopology())
        return;
    const auto &incoming = index->incomingLocals();
    LocalSearchNodes visited;
    const auto may_reach_dst = [&](const auto &self, Tile &current,
                                   CBNodeNameType type, int node,
                                   const LocalSearchNodes::Banks &banks) -> bool
    {
        // A landed DST can be the retained anchor or an endpoint eligible for a cut.
        if (type == CB_NODE_DST || !routeSearchHasStackRoom() || RouteSearchBudget::expired(budget))
            return true;
        const auto at = current.coord;
        const bool start_tile = &current == &tile;
        return visited.visit<false>({&current, type, node}, banks, [&]
        {
            const auto &known_deadends = current.cb.joint_dst_deadend.nodes;
            if (type == CB_NODE_JOINT && known_deadends.testBit(node))
                return false;
            const bool occupied_by_path = current.route_visits > (start_tile ? typed_visits : 0);
            const auto *reserved = start_tile ? reserved_joints : nullptr;
            if (!occupied_by_path &&
                (congestionNodeMask(current.cb, type).testBit(node) ||
                 (type == CB_NODE_LOCAL && (current.isPinNodeLeased(node) || inputLocalReserved(current, node))) ||
                 (type == CB_NODE_JOINT && (reserved ? reserved->testBit(node) : inputJointReserved(current, node)))))
            {
                // The root's own lease or reservation cannot prove anything
                // about its predecessors. Treat that proof as inconclusive.
                return start_tile && type == CB_NODE_JOINT && node == joint;
            }

            if (CrossbarTraversal::predecessors(*current.cb_type, type, node,
                    [&](CBNodeNameType previous_type, int previous)
                    { return self(self, current, previous_type, previous, banks); }, known_deadends))
                return true;
            const auto links = incoming.find({at.x, at.y, type, node});
            return links != incoming.end() &&
                std::ranges::any_of(links->second, [&](const auto &source)
                {
                    const auto source_banks = source.tile == &current ? banks : visited.banks(*source.tile);
                    return self(self, *source.tile, CB_NODE_LOCAL, source.local, source_banks);
                });
        });
    };
    if (!may_reach_dst(may_reach_dst, tile, CB_NODE_JOINT, joint, visited.banks(tile)))
        deadends.setBit(joint);
}
// Keep attempted nodes marked during a scan. Only sibling assignments backtrack over lease choices.
// Called by localSearch() and recursively for every available adjacent node.
static bool visitLocalPath(const LocalPathSearch &search,
                           const LocalNodePath &path, RouteSearchBudget &budget,
                           RouteSearchBudget::ProbeTimer &timer,
                           bool &reached_dst, LocalSearchNodes &active,
                           const LocalSearchNodes::Banks &banks)
{
    if (!budget.consumeState() || !routeSearchHasStackRoom() ||
        timer.expired(&budget, search.depth ? search.depth->budget : nullptr))
    {
        if (search.interrupted)
            *search.interrupted = true;
        return false;
    }
    const auto &current = path.node;
    const RouteTileVisit entrance{
        (path.parent ? current.tile != path.parent->node.tile : search.count_root)
            ? current.tile : nullptr};
    if (!entrance.accepted)
        return false;
    bool found_dst = current.type == CB_NODE_DST;
    const SearchStep step = [&]
    {
        const RouteSearchBudget::Pause pause{
            found_dst && search.dst_callback_runs_nested_search ? &budget : nullptr};
        return search.enter(path);
    }();
    // Give the visitor its own time when it starts a new backward trace.
    // Called when this typed search offers a node to its caller.
    if (step == SearchStep::done)
        return true;
    if (step == SearchStep::stop)
    {
        reached_dst |= found_dst;
        return false;
    }

    const auto follow = [&](const LocalSearchNode &previous)
    {
        if (!previous.tile || !previous.tile->cb_type ||
            !withinSearchWindow(previous.tile->coord, search.target, search.radius))
            return false;
        const auto next_banks = previous.tile == current.tile ? banks : active.banks(*previous.tile);
        bool keep = false;
        return active.visit(previous, next_banks, [&]
        {
            if (!search.available(path, previous))
                return false;
            if (search.depth)
            {
                const auto &bounds = search.depth->minimum_depth;
                const auto remaining = bounds.find({previous.tile, previous.type, previous.node});
                if (remaining != bounds.end() && remaining->second == std::numeric_limits<size_t>::max())
                    return false;
                // The final DST adds no depth. Reserve one step for its incoming JUMP.
                if (path.size > search.depth->limit ||
                    (remaining != bounds.end() &&
                     remaining->second > search.depth->limit - path.size))
                {
                    search.depth->cutoff = true;
                    found_dst = true;
                    return false;
                }
            }
            keep = !search.assign_sibling_inputs;
            return visitLocalPath(search, {previous, &path}, budget, timer,
                                  found_dst, active, next_banks);
        }, &keep);
    };
    // A depth cutoff before entering a node leaves it available to shorter paths.
    // Called by visitLocalPath() for Crossbar predecessors, successors and incoming LOCALs.
    const auto &crossbar = *current.tile->cb_type;
    static const NodeMask no_deadends;
    const auto &joint_deadends = search.check_joint_deadends
        ? current.tile->cb.joint_dst_deadend.nodes : no_deadends;
    const auto *physical_joints = current.tile->coord == search.target
        ? search.physical_target_joints : nullptr;
    const auto visit = [&](CBNodeNameType kind, int id)
    {
        if (physical_joints && kind == CB_NODE_JOINT && joint_deadends.testBit(id) &&
            !physical_joints->testBit(id))
            return false;
        return follow({current.tile, kind, id});
    };
    // Check live Landing for a marked JOINT when a free physical DST reaches it.
    // Called for each typed predecessor of the current node.
    const auto &pruned_deadends = physical_joints ? no_deadends : joint_deadends;
    const bool backward = search.direction == LocalSearchDirection::input;
    if (backward
        ? CrossbarTraversal::predecessors(crossbar, current.type, current.node, visit, pruned_deadends)
        : CrossbarTraversal::visitSuccessors(crossbar, current.type, current.node, visit))
        return true;

    if (backward && search.incoming)
    {
        const auto &index = *search.incoming;
        const auto &locals = index.incomingLocals();
        const auto at = current.tile->coord;
        const auto incoming = locals.find({at.x, at.y, current.type, current.node});
        if (incoming != locals.end() && visitSearchRange(0, incoming->second.size(), [&](size_t i)
            {
                const auto &source = incoming->second[i];
                return follow({source.tile, CB_NODE_LOCAL, source.local});
            }))
            return true;
    }

    reached_dst |= found_dst;
    if (!budget.states_left)
        return false;
    if (backward && search.check_joint_deadends && search.incoming && current.type == CB_NODE_JOINT &&
        (!physical_joints || !physical_joints->testBit(current.node)) &&
        !found_dst && !search.stopped())
    {
        // This typed walk tracks its own Tile entrances without leasing them.
        const bool target = current.tile->coord == search.target;
        uint8_t typed_visits = target ? search.unleased_target_visits : 0;
        for (auto *hop = &path; hop; hop = hop->parent)
            if (hop->node.tile == current.tile &&
                (hop->parent ? hop->parent->node.tile != current.tile : search.count_root))
                ++typed_visits;
        markJointDstDeadend(*current.tile, current.node, search.incoming, &budget,
                            target ? search.root_reserved_joints : nullptr,
                            typed_visits);
    }
    search.exhausted(path);
    return false;
}
// Visit admitted nodes once per typed search, or once per active sibling assignment.
// Called by localSearch() and recursively by visitLocalPath().

bool localSearch(const LocalPathSearch &search, const LocalNodePath &path)
{
    RouteSearchBudget budget{search.direction == LocalSearchDirection::output
        ? "localSearchForward" : "localSearchBackward"};
    RouteSearchBudget::enterSearch(&budget);
    bool reached_dst = false;
    RouteSearchBudget::ProbeTimer timer;
    LocalSearchNodes active;
    const auto with_prefix = [&](const auto &self, const LocalNodePath &prefix,
                                 absl::FunctionRef<bool()> next) -> bool
    {
        const auto with_node = [&]
        {
            return active.visit(prefix.node, active.banks(*prefix.node.tile), next);
        };
        return prefix.parent ? self(self, *prefix.parent, with_node) : with_node();
    };
    const auto banks = active.banks(*path.node.tile);
    const auto start = [&]
    {
        return active.visit(path.node, banks, [&]
        {
            return visitLocalPath(search, path, budget, timer, reached_dst, active, banks);
        });
    };
    const bool joined = path.parent ? with_prefix(with_prefix, *path.parent, start) : start();
    const bool expired = RouteSearchBudget::expired(&budget, search.depth ? search.depth->budget : nullptr);
    if (expired && search.interrupted)
        *search.interrupted = true;
    return !expired && joined;
}
// Explore pin paths in either direction using independent active masks and a root timer.
// Called by RouteEndpoints, visitTypedLandingEntries(), placementInputsCanGround() and routing tests.

#endif

// Exhaust numeric alternatives in order.
// Called by visitLocalPath(), RouteEndpoints::TerminalSearch::triedCompactPath() and visitBackwardPhysicalSources().
// Test the callback in numeric order because each candidate can end the scan.
bool visitSearchRange(size_t begin, size_t end, absl::FunctionRef<bool(size_t)> visit)
{
    for (size_t index = begin; index < end; ++index)
        if (visit(index))
            return true;
    return false;
}

// Search the selected 256-bit or 1024-bit bank in external numeric order.
// Called by localSearch(), RouteEndpoints and the trace searches.
bool visitSearchNodes(const CBType &type, CBNodeNameType kind, const NodeMask &mask,
                absl::FunctionRef<bool(int)> visit)
{
    return forEachSearchNode(type, kind, mask, visit);
}

// Filter the complete numeric order for RouteEndpoints's typed-node enumeration.
// Called by RouteEndpoints::orderedSrcNodes().
// Reachability must be combined with the order of the angle-ranked SRC list.
const std::vector<uint16_t> &
CrossbarTraversal::orderedSrcNodes(CBType &type, CBNodeNameType from_type,
                            int from_value, Coord angle)
{
    static const std::vector<uint16_t> empty;
    if (from_value < 0 || from_value >= CB_MAX_NODES)
        return empty;
    type.ensureDerivedMasks();
    const uint32_t key = (uint32_t(CBType::directionIndex(angle)) << 15) |
                         (uint32_t(from_type) << 12) | uint32_t(from_value);
    auto known = type.ordered_node_srcs_by_target.find(key);
    if (known != type.ordered_node_srcs_by_target.end())
        return known->second;
    auto &filtered = type.ordered_node_srcs_by_target[key];
    const auto *reachable = srcNodes(type, from_type, from_value);
    if (!reachable)
        return filtered;
    NodeMask allowed;
    for (uint16_t src : *reachable)
        allowed.setBit(src);
    for (uint16_t src : orderedSrcNodes(type, angle))
        if (allowed.testBit(src))
            filtered.push_back(src);
    return filtered;
}

} // namespace pnr

// Query the compact DST-to-SRC path through the same masks used by the router.
// Called by RouteDesign, RouteDump, routing_test and cb_sharing_test.
bool fpga::CBType::canJump(int dst, int src, int, int &joint, int *first_joint)
{
    const auto path = pnr::localSearch(*this, dst, src, {});
    joint = path ? path->joint : -1;
    if (first_joint)
        *first_joint = path ? path->joint2 : -1;
    return path.has_value();
}

// Keep the Crossbar's exact output-query interface on the shared local search.
// Used in cb_sharing_test.cpp, incremental_constant_packing.cpp, incremental_landing_packing.cpp and routing_test.cpp.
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
// Used in cb_sharing_test.cpp, incremental_constant_packing.cpp, incremental_landing_packing.cpp and routing_test.cpp.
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
// Used in incremental_constant_packing.cpp and incremental_landing_packing.cpp.
bool fpga::CBState::leaseIn(int dst, int local, int joint)
{
    if (dst < 0 || dst >= CB_MAX_NODES || local < 0 || local >= CB_MAX_NODES ||
        joint >= CB_MAX_NODES)
        return false;

    return pnr::leaseLocalInput(*this, dst, local, {joint});
}
