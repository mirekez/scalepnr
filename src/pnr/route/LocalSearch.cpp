#include "LocalSearch.h"
#include "LocalPathTraversal.h"
#include "RouteSearchCounts.h"
#include "InputRepairBudget.h"
#include "EndpointNodeLease.h"
#include "RouteTileVisit.h"
#include "FastSearch.h"
#include <absl/container/inlined_vector.h>

#include <algorithm>
#include <unordered_map>

#include "Tile.h"
#include "RouteSearchBudget.h"
#include "RouteSearchStack.h"
#include "SearchNodeMask.h"

namespace pnr
{

// Extend an existing root to the nearest reachable input in this Crossbar.
// Called by appendLocalLanding(), findDistributedLocalPath(), proveConstCanUseOtherWay() and visitMovingConnectionImpl().
std::vector<LocalEndpointNode> findLocalInputPath(
    const fpga::Tile &tile, fpga::CBNodeNameType root_type, const NodeMask &roots,
    const NodeMask &pins, absl::FunctionRef<bool(const LocalEndpointNode &)> available,
    size_t *root_count, size_t *visited_count)
{
    using namespace fpga;
    if (!tile.cb_type || roots == NodeMask{} || pins == NodeMask{} ||
        (root_type != CB_NODE_LOCAL && root_type != CB_NODE_JOINT && root_type != CB_NODE_DST))
        return {};

    std::vector<LocalEndpointNode> path;
    visitAllLocalForward(InputExtension{*tile.cb_type, root_type, roots, pins, available, path,
                                      root_count, visited_count});
    return path;
}

// Search one Crossbar from a retained terminal or a set of mapped LOCAL roots.
// Called by visitAllLocalForward() for a multi-root input extension.
static bool reachNearestInput(const InputExtension &request)
{
    using namespace fpga;
    const auto &[cb, root_type, roots, pins, available, path, root_count, visited_count] = request;
    RouteSearchBudget budget{"localForwardSearch"};
    if (!RouteSearchBudget::enterSearch(&budget))
        return false;
    // All eligible roots start at depth zero. The first path to each relay
    // is shortest. For equal depths retain the LOCAL before the JOINT.
    NodeMask explored_locals, explored_joints;
    struct StepNode
    {
        LocalEndpointNode node;
        const StepNode *parent;
    };
    using Layer = absl::InlinedVector<StepNode, 8>;
    Layer start;
    // Put every eligible root in the same initial STEP.
    // Called by reachNearestInput() for each bit in the mapped root mask.
    visitAllMaskedSearchNodes(cb, root_type, roots, [&](int root)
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
            // Add each free node once at its first reachable depth.
            // Called by walk() for the LOCAL and JOINT successor masks.
            const auto follow = [&](CBNodeNameType kind, const NodeMask &nodes, NodeMask &seen)
            {
                visitAllMaskedSearchNodes(cb, kind, nodes & ~seen, [&](int id)
                {
                    const LocalEndpointNode child{kind, id};
                    seen.setBit(id);
                    if (available(child))
                        next.push_back({child, &item});
                    return false;
                });
            };
            follow(CB_NODE_LOCAL, locals, explored_locals);
            follow(CB_NODE_JOINT, joints, explored_joints);
        }
        if (!next.empty())
            self(self, next);
    };
    walk(walk, start);
    std::ranges::reverse(path);
    return !path.empty();
}

// Offer each reachable terminal JOINT once per search while preserving complete topology enumeration.
// Called by visitAllLocalForward() and visitAllLocalBackward() for compact paths.
// Each reached JOINT needs a callback with the predecessor that reached it.
static bool visitAllCompactPinPaths(const CompactPinSearch &request, LocalSearchDirection direction)
{
    const auto &[type, local, jump, blocked_joints, visit, order, enumerate_all, root_type] = request;
    const bool output = direction == LocalSearchDirection::output;
    type.ensureDerivedMasks();
    const auto links = forwardSearchMasks(type, output ? root_type : fpga::CB_NODE_DST,
                                         output ? local : jump);
    if ((output ? links.sources.testBit(jump) : links.locals.testBit(local)) && visit({}))
        return true;
    const NodeMask &start = links.joints;
    const NodeMask &end = output ? type.src_reachable_joints.get(jump).nodes
                                 : type.local_reachable_joints.get(local).nodes;
    NodeMask available_start = start & ~blocked_joints;
    NodeMask available_end = end & ~blocked_joints;
    // Consume a terminal JOINT before invoking the routing callback.
    // Called for one-hop and two-hop paths in visitAllCompactLocalPaths().
    const auto offer = [&](int joint, int before = -1)
    {
        if (!enumerate_all)
        {
            available_start.clearBit(joint);
            available_end.clearBit(joint);
        }
        return visit({joint, before});
    };
    const bool shortest_first = order == LocalPathOrder::shortest_first;
    if (shortest_first && visitAllMaskedSearchNodes(type, fpga::CB_NODE_JOINT,
            available_start & available_end, [&](int joint) { return offer(joint); }))
        return true;

    if (root_type == fpga::CB_NODE_JOINT)
        return false; // The starting JOINT already occupies one of the two compact slots.
    return visitAllMaskedSearchNodes(type, fpga::CB_NODE_JOINT, available_start,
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
            return visitAllMaskedSearchNodes(type, fpga::CB_NODE_JOINT,
                type.joint_joint.get(first).nodes & available_end,
                [&](int second) { return offer(second, first); });
        });
}

// Route compact pin checks through the same directional engines as longer pin paths.
// Called by visitAllLocalPinPaths(), localSearchEntries(), localInputPaths() and visitAllCompactLandingEntries().
static bool visitAllCompactLocalPaths(fpga::CBType &type, LocalSearchDirection direction,
                                   int local, int jump, const NodeMask &blocked_joints,
                                   absl::FunctionRef<bool(LocalPath)> visit, LocalPathOrder order,
                                   bool enumerate_all = false)
{
    const CompactPinSearch pin{type, local, jump, blocked_joints, visit, order, enumerate_all};
    return direction == LocalSearchDirection::output ? visitAllLocalForward(pin) : visitAllLocalBackward(pin);
}

// Visit exact LOCAL paths under an independent state and time budget.
// Called by sinkMoving(), findLocalPinPath(),
// localInputPaths(), attachSharedDestinationLocalFanout() and visitMovingConnection().
bool visitAllLocalPinPaths(fpga::CBType &type, LocalSearchDirection direction,
                        int local, int jump, const NodeMask &blocked_joints,
                        absl::FunctionRef<bool(LocalPath)> visit, LocalPathOrder order)
{
    if (local < 0 || local >= CB_MAX_NODES || jump < 0 || jump >= CB_MAX_NODES)
        return false;

    const bool output = direction == LocalSearchDirection::output;
    RouteSearchBudget budget{output ? "localSearchOutput" : "localSearchInput"};
    RouteSearchBudget::enterSearch(&budget);
    bool matched = false;
    visitAllCompactLocalPaths(type, direction, local, jump, blocked_joints, [&](LocalPath path)
    {
        if (!budget.consumeState() || RouteSearchBudget::expired(&budget))
            return true;
        matched = visit(path);
        return matched || RouteSearchBudget::expired(&budget);
    }, order);
    return !RouteSearchBudget::expired(&budget) && matched;
}

// Return the first eligible compact path between a LOCAL and one SRC or DST.
// Called by CBType::canIn(), CBType::canOut(), findCompactPathToSrc(), targetDstCanEnterPin(),
// routeOutTry(), visitFixedConnection(), fanout checks, route diagnostics and the pin path tests.
std::optional<LocalPath> findLocalPinPath(fpga::CBType &type,
                                          LocalSearchDirection direction, int local,
                                          int jump, const NodeMask &blocked_joints)
{
    std::optional<LocalPath> result;
    const bool found = visitAllLocalPinPaths(type, direction, local, jump, blocked_joints,
        [&](LocalPath path)
        {
            result = path;
            return true;
        });
    return found ? result : std::nullopt;
}

// Test for any free, resolved Takeoff from the output LOCAL.
// Called by CBState::hasFreeOut() and anyFreeRoutableOutputCandidate().
// Each surviving SRC needs its own resolved physical-anchor check.
bool hasFreeTakeoff(const fpga::CBState &state, int local)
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
        return visitAllMaskedSearchNodes(type, fpga::CB_NODE_SRC, sources & ~unavailable,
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
    visitAllMaskedSearchNodes(type, fpga::CB_NODE_JOINT,
        type.local_joint.get(local).nodes & free_joints,
        [&](int first)
        {
            if (has_free_jump(type.joint_reachable_srcs.get(first).nodes))
                return true;
            return visitAllMaskedSearchNodes(type, fpga::CB_NODE_JOINT,
                type.joint_joint.get(first).nodes & free_joints,
                [&](int second)
                {
                    return has_free_jump(type.joint_reachable_srcs.get(second).nodes);
                });
        });
    return !RouteSearchBudget::expired(&budget) && found;
}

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
// Called by RouteEndpoints::TerminalSearch::tried_compact_path(), landing_detail::visitAllLeasedIngresses(),
// RouteDesign::failRouting(), RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// visitAllFastPathsToAnchor(), dumpBackwardTerminalReport(), fixedInputHasUsablePredecessor(),
// groundFromSiblingAnchor(), landingPreemptionPath(), printMovingTerminalAlternatives(),
// visitBackwardToTakeoff(), targetPinsMayHaveUnreservedEntry() and visitTrunkLanding(), with calls in
// backwards_resolve.cpp, cb_sharing_test.cpp, endpoint_search.cpp, incremental_constant_packing.cpp,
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
    visitAllMaskedSearchNodes(type, fpga::CB_NODE_DST, incoming,
        [&](int dst)
        {
            visitAllCompactLocalPaths(type, LocalSearchDirection::input, local, dst, {},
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
// Return every physical input path independently of routing callback refusals.
// Called by route diagnostics in RouteDesign.cpp and RouteDump.cpp.
std::vector<LocalPath> localInputPaths(fpga::CBType &type, int local, int dst)
{
    std::vector<LocalPath> paths;
    if (local >= 0 && local < CB_MAX_NODES && dst >= 0 && dst < CB_MAX_NODES)
        visitAllCompactLocalPaths(type, LocalSearchDirection::input, local, dst, {},
            [&](LocalPath path)
            {
                paths.push_back(path);
                return false;
            }, LocalPathOrder::shortest_first, /*enumerate_all=*/true);
    return paths;
}

// Keep each compact Landing path live while its upstream continuation runs.
// Called by visitLandingEntriesByAngle() for compact Landing.
bool visitAllCompactLandingEntries(fpga::CBType &type, int pin, int dst,
                                absl::FunctionRef<bool(const fpga::CBType::TerminalEntry &)> visit,
                                absl::FunctionRef<bool()> stopped)
{
    bool accepted = false;
    visitAllCompactLocalPaths(type, LocalSearchDirection::input, pin, dst, {}, [&](LocalPath path)
    {
        if (stopped())
            return true;
        accepted = visit({static_cast<uint16_t>(dst), static_cast<int16_t>(path.joint),
                          static_cast<int16_t>(path.joint2)});
        return accepted;
    }, LocalPathOrder::shortest_first, /*enumerate_all=*/true);
    return accepted;
}

// Validate the live leases of an exact input path after local search selects it.
// Called by landing_detail::visitAllLeasedIngresses(), RouteDesign::sinkMoving(),
// dumpBackwardTerminalReport(), dumpTargetCandidateSummaryLog(), dumpTaskLastHopOptions(), leaseLocalInput(),
// logBackwardJoinState(), logTargetTileEntryTable(), visitBackwardToTakeoff(), visitFixedConnection(),
// visitMovingConnection() and visitTrunkLanding(), with calls in 7.1_moving_destination_find_place.cpp.
bool canUseLocalInput(const fpga::CBState &state, int dst, int local,
                      LocalPath path, bool reuse_dst)
{
    return (reuse_dst || !state.dst_busy.nodes.testBit(dst)) &&
           !state.local_busy.nodes.testBit(local) &&
           terminalEntryAvoidsReservedJoints(path.joint, path.joint2,
                                              state.joint_busy.nodes);
}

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

    return visitAllMaskedSearchNodes(*tile.cb_type, fpga::CB_NODE_LOCAL,
        pins & ~(tile.pin_state.leased_nodes | tile.cb.local_busy.nodes),
            [&](int pin)
            {
                return findLocalPinPath(*tile.cb_type, LocalSearchDirection::input,
                                   pin, dst, tile.cb.joint_busy.nodes |
                                      tile.cb.joint_dst_deadend.nodes).has_value();
            });
}

// Admit pins with a possible compact or typed Landing path.
// Called by visitFixedConnection().
// Each input and each predecessor has a different connectivity mask.
bool targetPinsMayHaveUnreservedEntry(const fpga::Tile &tile, NodeMask pins,
                                       const NodeMask &reserved_joints)
{
    if (!tile.cb_type)
        return false;

    const NodeMask &incoming = tile.incoming_dst_nodes;
    const NodeMask unavailable = reserved_joints | tile.cb.joint_dst_deadend.nodes;
    return visitAllMaskedSearchNodes(*tile.cb_type, fpga::CB_NODE_LOCAL, pins,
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
// Called by targetPinsMayHaveUnreservedEntry() and visitAllFastPathsToAnchor().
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
// Called by RouteEndpoints::srcNodes() and visitTakeoffSources().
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

// Find a distinct LOCAL predecessor through a directed chain of JOINTs, visiting each JOINT once.
// Called by routeTileHasIncomingForLocalNodes(), supportsLocalNodes() and checkLocalFanoutChain().
bool hasLocalInputEntry(const fpga::CBType &cb, int pin)
{
    NodeMask visited_joints;
    return visitAllLocalArcs(cb, LocalSearchDirection::input, LocalArcPath{CB_NODE_LOCAL, pin},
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

// Check input reachability from resolved DSTs and optionally collect one path's JOINTs.
// Called by mandatoryInputJoints() to shortlist and verify reservations.
// Each incoming DST has its own arcs and only the successful path supplies the JOINTs.
static bool findInputPath(const CBType& cb, int local, const NodeMask& incoming_dsts,
                   int excluded_joint, NodeMask* path_joints = nullptr)
{
    std::array<NodeMask, CB_NODE_DST + 1> visited;
    return incoming_dsts.for_each_set_bit([&](int dst) {
        return pnr::visitAllLocalArcs(cb, pnr::LocalSearchDirection::output, {CB_NODE_DST, dst},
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

// Use the same compact path order for a DST, JOINT or output LOCAL.
// Called by selectJointToSrc(), selectTakeoffPath() and findCompactTransitPath().
static std::optional<LocalPath> findCompactPathToSrc(CBType &type, CBNodeNameType kind,
                                                    int node, int src, const NodeMask &blocked)
{
    if (kind == CB_NODE_LOCAL)
        return findLocalPinPath(type, LocalSearchDirection::output, node, src, blocked);
    if (kind != CB_NODE_DST && kind != CB_NODE_JOINT)
        return std::nullopt;
    std::optional<LocalPath> result;
    const auto accept = [&](LocalPath path) { result = path; return true; };
    visitAllLocalForward(CompactPinSearch{type, node, src, blocked, accept,
                                         LocalPathOrder::shortest_first, false, kind});
    return result;
}

// Resolve a compact DST to SRC connection under the supplied JOINT exclusions.
// Called by CBType::canJump() and visitBackwardToTakeoff().
std::optional<LocalPath> findCompactTransitPath(CBType &type, int dst, int src, const NodeMask &blocked)
{
    return findCompactPathToSrc(type, CB_NODE_DST, dst, src, blocked);
}

// Prefer a free path and allow only untried occupied JOINTs in a replacement proof.
// Called by selectPreferredJointToSrc() and visitTakeoffSources().
std::optional<LocalPath> selectTakeoffPath(const Tile &tile, CBNodeNameType kind, int node,
                                           int src, const NodeMask &rejected, bool allow_occupied)
{
    const auto &busy = tile.cb.joint_busy.nodes;
    auto path = findCompactPathToSrc(*tile.cb_type, kind, node, src, busy | rejected);
    if (!path && allow_occupied && busy != NodeMask{})
        path = findCompactPathToSrc(*tile.cb_type, kind, node, src, rejected);
    return path;
}

// Select exact JOINTs before a Takeoff or transit jump to an SRC.
// Called by dumpBackwardTerminalReport() and visitBackwardToTakeoff().
int selectJointToSrc(const Tile &tile, CBNodeNameType from_type, int from_node,
                     int src, int *joint2, bool free_joints_only)
{
    if (!tile.cb_type)
        return -2;
    const auto path = findCompactPathToSrc(*tile.cb_type, from_type, from_node, src,
                                  free_joints_only ? tile.cb.joint_busy.nodes : NodeMask{});
    if (joint2)
        *joint2 = path ? path->joint2 : -1;
    return path ? path->joint : -2;
}

// Build inverse Crossbar masks for callers that construct numeric topology explicitly.
// Called by RouteEndpoints::prepareBackwardTrace() and the angle and stack regressions.
BackwardCrossbarMasks CrossbarTraversal::backwardMasks(const CBType &type)
{
    return type.buildBackwardMasks();
}

// Visit direct CB arcs in typed numeric order until a candidate is accepted.
// Called by visitAllLocalBackward() and visitAllLocalForward(), visitAllLocalPaths() and route validation tests.
bool CrossbarTraversal::visitAllSuccessors(
    const fpga::CBType &cb, fpga::CBNodeNameType kind, int id,
    absl::FunctionRef<bool(fpga::CBNodeNameType, int)> visit)
{
    if (id < 0 || id >= CB_MAX_NODES)
        return false;
    auto mask = [&](const NodeMask &bits, fpga::CBNodeNameType type)
    {
        return visitAllMaskedSearchNodes(cb, type, bits, [&](int node) { return visit(type, node); });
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
    return visitAllLocalNodes(crossbar, LocalSearchDirection::output, CB_NODE_LOCAL, local,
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
// Called by visitAllLocalBackward() and visitAllLocalForward(), visitAllLocalPaths() and markJointDstDeadend().
// Each ordered predecessor carries a distinct typed node and has its own lease.
bool CrossbarTraversal::visitAllPredecessors(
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
// Bound sparse masks by the largest LOCAL or JOINT ID in the complete Crossbar banks.
// Called by visitAllLocalForward(), visitAllLocalBackward() and freeTransitSources().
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
}

// Find a constant path in one Crossbar, preferring LOCAL successors.
// Called by mandatoryConstantInputJoints() and constantInputPathAvailable().
// Each root has different successors and can independently complete the path.
bool findConstantInputPath(const CBType& crossbar, const NodeMask& roots,
                           const NodeMask& targets, absl::FunctionRef<bool(bool, int)> available,
                           NodeMask* path_joints)
{
    NodeMask visited_locals, visited_joints;
    // Keep only the JOINTs on the accepted constant input path.
    // Called by visitAllLocalForward() for every node in the constant component.
    // The parent chain identifies which of the visited JOINTs belong to this path.
    const auto enter = [&](const LocalArcPath &path)
    {
        const bool joint = path.type == CB_NODE_JOINT;
        if (!joint && path.type != CB_NODE_LOCAL)
            return SearchStep::stop;
        auto &visited = joint ? visited_joints : visited_locals;
        if (visited.testBit(path.node))
            return SearchStep::stop;
        visited.setBit(path.node);
        if ((joint || !roots.testBit(path.node)) && !available(joint, path.node))
            return SearchStep::stop;
        if (joint || !targets.testBit(path.node))
            return SearchStep::expand;
        if (path_joints)
            for (auto *at = path.parent; at; at = at->parent)
                if (at->type == CB_NODE_JOINT)
                    path_joints->setBit(at->node);
        return SearchStep::done;
    };
    return roots.for_each_set_bit([&](int root)
    {
        return visitAllLocalForward(LocalReachability{crossbar, {CB_NODE_LOCAL, root}, enter,
            [](const LocalArcPath &) { return false; }, true});
    });
}

// Enumerate every adjacent Crossbar node without imposing a mesh direction.
// Called by visitAllLocalComponentArcs() to expand one level in the requested direction.
static bool visitAllLocalRow(const CBType &type, LocalSearchDirection direction, LocalEndpointNode from,
                             absl::FunctionRef<bool(CBNodeNameType, int)> visit, bool locals_first)
{
    if (locals_first && direction == LocalSearchDirection::output && from.type != CB_NODE_SRC)
    {
        const auto links = forwardSearchMasks(type, from.type, from.value);
        const auto offer = [&](CBNodeNameType kind, const NodeMask &mask)
        {
            return visitAllMaskedSearchNodes(type, kind, mask, [&](int id) { return visit(kind, id); });
        };
        return offer(CB_NODE_LOCAL, links.locals) || offer(CB_NODE_JOINT, links.joints) ||
               offer(CB_NODE_SRC, links.sources);
    }
    return direction == LocalSearchDirection::output
        ? CrossbarTraversal::visitAllSuccessors(type, from.type, from.value, visit)
        : CrossbarTraversal::visitAllPredecessors(type, from.type, from.value, visit);
}

// Limit a directional search to one adjacent row for a clock or held Landing.
// Called by visitAllClockTreeEdges() and visitMovingConnectionImpl().
bool visitAllAdjacentLocalNodes(const CBType &type, LocalSearchDirection direction, LocalEndpointNode from,
                             absl::FunctionRef<bool(CBNodeNameType, int)> visit, bool locals_first)
{
    const LocalArcPath root{from.type, from.value};
    // Offer an immediate neighbor and keep deeper nodes for the next clock layer or Landing step.
    // Called by visitAllLocalComponentArcs() at the root and each directly connected node.
    const auto adjacent = [&](const LocalArcPath &at)
    {
        if (!at.parent)
            return SearchStep::expand;
        return visit(at.type, at.node) ? SearchStep::done : SearchStep::stop;
    };
    const LocalReachability row{type, root, adjacent, [](const LocalArcPath &) { return false; }, locals_first};
    return direction == LocalSearchDirection::output ? visitAllLocalForward(row) : visitAllLocalBackward(row);
}

// Follow directed arcs while keeping the complete current path available to the caller.
// Called by visitAllLocalForward(), visitAllLocalBackward() and recursively on each accepted arc.
static bool visitAllLocalComponentArcs(const LocalReachability &request, LocalSearchDirection direction)
{
    const auto &[type, root, enter, exhausted, locals_first] = request;
    const auto step = enter(root);
    if (step != SearchStep::expand)
        return step == SearchStep::done;
    const auto follow = [&](CBNodeNameType next, int id)
    {
        return visitAllLocalComponentArcs({type, {next, id, &root}, enter, exhausted, locals_first}, direction);
    };
    return visitAllLocalRow(type, direction, {root.type, root.node}, follow, locals_first) || exhausted(root);
}

// Submit a reachability proof with the caller's masks and path callback.
// Called by visitAllLocalNodes(), placement reservation checks, preemption and terminal depth measurement.
bool visitAllLocalArcs(const CBType &type, LocalSearchDirection direction, const LocalArcPath &root,
                       absl::FunctionRef<SearchStep(const LocalArcPath &)> enter,
                       absl::FunctionRef<bool(const LocalArcPath &)> exhausted)
{
    const LocalReachability query{type, root, enter, exhausted};
    return direction == LocalSearchDirection::output ? visitAllLocalForward(query) : visitAllLocalBackward(query);
}

// Traverse a Crossbar when the caller only needs the current node type and number.
// Called by Moving, Landing, preemption, backward component and placement reachability checks.
bool visitAllLocalNodes(const CBType &type, LocalSearchDirection direction, CBNodeNameType kind, int node,
                        absl::FunctionRef<SearchStep(CBNodeNameType, int)> enter,
                        absl::FunctionRef<bool(CBNodeNameType, int)> exhausted)
{
    return visitAllLocalArcs(type, direction, {kind, node},
        [&](const LocalArcPath &path) { return enter(path.type, path.node); },
        [&](const LocalArcPath &path) { return exhausted(path.type, path.node); });
}

// Borrow the three direct-connectivity masks for this arrival node.
// Called by TraceRouteForward::visitAllFastForward() and visitAllForwardTransit(), with calls in angle_priority.cpp.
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

    // Record the first path to each new exit without allocating for unused node ranges.
    // Called by tryJoint() on each reachable LOCAL or JOINT.
    // Set bits identify distinct array entries that need the current predecessor.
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

    // Resolve a selected exit to its first predecessor in constant time.
    // Called by visitAllLocalForward() for exits in the discovered mask.
    size_t at(int node) const
    {
        return indices[blocks[node / 128] - 1][node % 128];
    }
};
constexpr size_t no_parent = std::numeric_limits<size_t>::max();

// Add each internal node at most once and keep its predecessor index stable across growth.
// Called by reachableTransitExits() and tryJoint().
void appendTransitNodes(TransitNodes &nodes, const ForwardSearchMasks &links,
                        NodeMask &locals, NodeMask &joints, int words, size_t parent,
                        size_t level)
{
    // Consume each eligible LOCAL or JOINT in the first layer that reaches it.
    // Called for the two internal rows by appendTransitNodes().
    // Each set bit needs its own path record for the eventual callback.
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
    append(CB_NODE_LOCAL, links.locals, locals);
    append(CB_NODE_JOINT, links.joints, joints);
}

// Expand one relay layer per call while deeper exits can affect the current search.
// Called by reachableTransitExits() and recursively for the next layer.
// Each newly reached node has its own adjacency row and each exit needs one predecessor.
void tryJoint(TransitNodes &nodes, size_t first, NodeMask &locals, NodeMask &joints,
              int words, NodeMask &exits, ExitParents *parents,
              absl::FunctionRef<ForwardSearchMasks(CBNodeNameType, int)> adjacency,
              absl::FunctionRef<bool()> stopped, size_t relay_limit)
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
        if (nodes[index].path.depth < relay_limit)
            appendTransitNodes(nodes, row, locals, joints, words, index, nodes[index].path.depth + 1);
    }
    if (nodes.size() > end)
        tryJoint(nodes, end, locals, joints, words, exits, parents, adjacency, stopped, relay_limit);
}

// Collect exits within the relay allowance, or all exits for an unrestricted topology query.
// Called by visitAllRelaysToSrcs() and visitAllLocalForward() for freeTransitSources().
NodeMask reachableTransitExits(const ForwardSearchMasks &links, int words,
                               const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                               absl::FunctionRef<ForwardSearchMasks(CBNodeNameType, int)> adjacency,
                               absl::FunctionRef<bool()> stopped,
                               TransitNodes &nodes, ExitParents *parents,
                               size_t relay_limit = std::numeric_limits<size_t>::max())
{
    NodeMask locals = blocked_locals, joints = blocked_joints, exits = links.sources;
    appendTransitNodes(nodes, links, locals, joints, words, no_parent, 1);
    if (!nodes.empty())
        tryJoint(nodes, 0, locals, joints, words, exits, parents, adjacency, stopped, relay_limit);
    return exits;
}

// Test whether a Crossbar row contains an unblocked internal node.
// Called by visitAllLocalForward() and visitAllLocalBackward() before scanning internal chains.
// Each word covers a separate range of node IDs and can end the scan early.
bool hasUnblockedTransit(const NodeMask &links, const NodeMask &blocked, int words)
{
    for (int word = 0; word < words; ++word)
        if (links.words[word] & ~blocked.words[word])
            return true;
    return false;
}

} // namespace

// Find the selected DST from the SRC using the valid range of relay IDs.
// Called by visitAllLocalBackward() for a selected DST.
static bool visitAllRelaysToDst(const BackwardRelays &request)
{
    const auto &[type, reverse, src, dst, blocked_locals, blocked_joints, visit, stopped, depth] = request;
    const int words = type.backward_masks.get() == &reverse ? transitWordCount(type) : NodeMask::words_count;
    const auto &dst_locals = type.dst_local.get(dst).nodes;
    const auto &dst_joints = type.dst_joint.get(dst).nodes;
    if (!hasUnblockedTransit(dst_locals, blocked_locals, words) &&
        !hasUnblockedTransit(dst_joints, blocked_joints, words))
        return false;
    NodeMask seen_locals, seen_joints;
    std::optional<bool> decision;
    // Only an incomplete subtree needs a depth. Completed and active relays use one bit.
    std::unordered_map<int, size_t> incomplete_at;
    // Keep each relay on the stack while exploring its incoming paths within STEP.
    // Called by visitAllLocalBackward() and recursively for the next JOINT or LOCAL.
    // Each reverse row has different predecessors and each callback can end the search.
    const auto descend = [&](const auto &self, const NodeMask &locals, const NodeMask &joints,
                             const NodeMask *prior_locals, const NodeMask *prior_joints,
                             const CrossbarPath *parent, bool &incomplete) -> bool
    {
        if (!routeSearchHasStackRoom())
            return false;
        const size_t level = parent ? parent->depth + 1 : 1;
        // Visit free relays in node order within the Crossbar's LOCAL and JOINT banks.
        // Called by descend() to try adjacent relays before extending their paths.
        // The two node types have independent numbering, occupancy and outgoing arcs.
        const auto each_relay = [&](auto &&follow)
        {
            for (auto kind : {CB_NODE_LOCAL, CB_NODE_JOINT})
            {
                const bool local = kind == CB_NODE_LOCAL;
                const auto &row = local ? locals : joints;
                const auto &blocked = local ? blocked_locals : blocked_joints;
                auto &seen = local ? seen_locals : seen_joints;
                const auto *prior = local ? prior_locals : prior_joints;
                for (int word = 0; word < words; ++word)
                {
                    if (!row.words[word])
                        continue;
                    auto available = row.words[word] & ~blocked.words[word];
                    for (; available; available &= available - 1)
                    {
                        const int node = word * 128 + NodeMask::ctz128(available);
                        // An ancestor or the parent shortcut can reach this node first,
                        // but a shorter prefix may need the skipped arc to fit in STEP.
                        if (seen.testBit(node) || (prior && prior->testBit(node)))
                        {
                            if (depth.remaining != std::numeric_limits<size_t>::max())
                                incomplete = true;
                            continue;
                        }
                        const int key = node + (local ? 0 : CB_MAX_NODES);
                        if (!incomplete_at.empty())
                        {
                            const auto previous = incomplete_at.find(key);
                            if (previous != incomplete_at.end() && previous->second <= level)
                            {
                                incomplete = true;
                                continue;
                            }
                        }
                        if (!depth.allows(level))
                        {
                            incomplete = true;
                            return false;
                        }
                        if (follow(CrossbarBridge{kind, node}, seen, key))
                            return true;
                    }
                }
            }
            return false;
        };
        // Match an available predecessor directly to the chosen DST.
        // Called at entry and on each adjacent relay before going deeper.
        // The first shared bit in the two independent node spaces selects the actual relay.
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
                        incomplete = true;
                    return true;
                }
            }
            return false;
        };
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
            bool child_incomplete = false;
            if (self(self, next_locals.get(relay.node).nodes, next_joints.get(relay.node).nodes,
                     &locals, &joints, &path, child_incomplete))
                return true;
            if (child_incomplete)
            {
                incomplete = true;
                seen.clearBit(relay.node);
                incomplete_at[key] = level;
            }
            return false;
        });
    };
    bool incomplete = false;
    descend(descend, reverse.source_locals.get(src).nodes, reverse.source_joints.get(src).nodes,
            nullptr, nullptr, nullptr, incomplete);
    return decision.value_or(false);
}

// Try indirect SRCs after the direct departures have failed.
// Called by visitAllLocalForward() for indirect departures.
// Each path needs a pointer to its own parent after the node array stops growing.
static bool visitAllRelaysToSrcs(const ForwardRelays &request)
{
    const auto &[type, arrival_type, arrival, blocked_locals, blocked_joints, select, visit, stopped, depth] = request;
    // Resolve a row of directed arcs without applying the JUMP order.
    // Called by visitAllLocalForward() and tryJoint() for each internal node.
    const auto adjacency = [&](CBNodeNameType kind, int node) -> ForwardSearchMasks
    {
        return forwardSearchMasks(type, kind, node);
    };
    NodeMask locals = blocked_locals, joints = blocked_joints;
    if (arrival_type == CB_NODE_LOCAL)
        locals.setBit(arrival);
    else if (arrival_type == CB_NODE_JOINT)
        joints.setBit(arrival);
    const int words = transitWordCount(type);
    const auto links = adjacency(arrival_type, arrival);
    if (!(hasUnblockedTransit(links.locals, locals, words) ||
          hasUnblockedTransit(links.joints, joints, words)) || !depth.allows(1))
        return false;

    TransitNodes nodes;
    ExitParents parents;
    // Until STEP is known to be too short, only an eligible exit can request
    // a deeper pass. Occupied and overshooting exits must be filtered first.
    const size_t relay_limit = depth.cutoff && !*depth.cutoff
        ? std::numeric_limits<size_t>::max() : depth.remaining;
    const NodeMask endpoints = reachableTransitExits(links, words, locals, joints,
        adjacency, stopped, nodes, &parents, relay_limit) & ~links.sources;
    // Only link pointers after the last possible reallocation.
    for (auto &node : nodes)
        if (node.parent != no_parent)
            node.path.previous = &nodes[node.parent].path;
    // Continue through the path to one eligible SRC within STEP.
    // Called by the JUMP engine for eligible departures in its chosen order.
    const auto follow = [&](int src)
    {
        const auto &path = nodes[parents.at(src)].path;
        return depth.allows(path.depth) && visit(src, &path);
    };
    return select(endpoints, follow);
}

// Prefer a free path to the selected SRC and retain the original JOINTs for an optional replacement proof.
// Called by visitAllFastPathsToAnchor().
int selectPreferredJointToSrc(const fpga::Tile &tile, fpga::CBNodeNameType type,
                              int node, int src, int &joint2, bool allow_occupied)
{
    if (!tile.cb_type)
        return -2;
    const auto path = selectTakeoffPath(tile, type, node, src, {}, allow_occupied);
    joint2 = path ? path->joint2 : -1;
    return path ? path->joint : -2;
}

// Follow each JOINT and then each LOCAL without a direction filter.
// Called by visitAllForwardJoinNodes() after it exhausts direct SRCs.
// Each internal node starts a recursive continuation with a separate result.
bool visitAllForwardRelays(const LocalSearchNode &from, const ForwardSearchMasks &links,
                        absl::FunctionRef<bool(fpga::CBNodeNameType, int)> follow,
                        absl::FunctionRef<bool()> stopped)
{
    const auto &cb = *from.tile->cb_type;
    const auto &joints = from.type == CB_NODE_SRC ? cb.src_joint.get(from.node).nodes : links.joints;
    for (int joint = joints.firstSetBit(); joint >= 0; joint = joints.nextSetBit(joint + 1))
    {
        if (stopped())
            return false;
        if (follow(CB_NODE_JOINT, joint))
            return true;
    }
    for (int local = links.locals.firstSetBit(); local >= 0; local = links.locals.nextSetBit(local + 1))
    {
        if (stopped())
            return false;
        if (follow(CB_NODE_LOCAL, local))
            return true;
    }
    return false;
}

// Find SRCs reachable from a DST under the supplied LOCAL and JOINT restrictions.
// Called by freeTransitSources(Tile &, int) during Fanout branch selection.
NodeMask freeTransitSources(const fpga::CBType &type, int dst,
                            const NodeMask &blocked_locals, const NodeMask &blocked_joints)
{
    NodeMask sources;
    visitAllLocalForward(ReachableSources{type, dst, blocked_locals, blocked_joints, sources});
    return sources;
}

// Exhaust numeric alternatives in order.
// Called by visitAllLocalPaths(), RouteEndpoints::TerminalSearch::triedCompactPath() and visitBackwardPhysicalSources().
// Test the callback in numeric order because each candidate can end the scan.
bool visitAllSearchRange(size_t begin, size_t end, absl::FunctionRef<bool(size_t)> visit)
{
    for (size_t index = begin; index < end; ++index)
        if (visit(index))
            return true;
    return false;
}

// Search the selected 256-bit or 1024-bit bank in external numeric order.
// Called by visitAllLocalForward(), RouteEndpoints and the trace searches.
bool visitAllSearchNodes(const CBType &type, CBNodeNameType kind, const NodeMask &mask,
                absl::FunctionRef<bool(int)> visit)
{
    return visitAllMaskedSearchNodes(type, kind, mask, visit);
}

// Offer each DST once when a reverse chain must contain an intervening LOCAL.
// Called by visitAllLocalBackward() for a Takeoff through a LOCAL.
static bool visitAllTakeoffLocalRelays(const TakeoffViaLocal &request)
{
    const auto &[tile, src, live, inputs, blocked_locals, reserved, budget, stopped, exhausted_joint, visit, depth] = request;
    if (live.src_busy.nodes.testBit(src))
        return false;
    // A driver LOCAL with no CB predecessors cannot serve as a transit relay.
    if (inputs.source_joints.get(src).nodes == NodeMask{} &&
        !visitAllSearchNodes(*tile.cb_type, CB_NODE_LOCAL, inputs.source_locals.get(src).nodes,
            [&](int local)
            {
                return inputs.local_dsts.get(local).nodes != NodeMask{} ||
                       inputs.local_joints.get(local).nodes != NodeMask{} ||
                       inputs.local_locals.get(local).nodes != NodeMask{};
            }))
        return false;
    // A JOINT reached before any LOCAL cannot offer a DST yet. Once a LOCAL
    // has been traversed it has a different set of usable predecessors.
    NodeMask offered_dsts;
    std::unordered_map<int, size_t> shortest_prefix;
    // Walk one reverse arc while keeping this frame marked until its visitor returns.
    // Called by visitAllLocalBackward() at the SRC and recursively for each available relay.
    const auto search = [&](const auto &self, CrossbarBridge current, const CrossbarPath *path,
                            bool has_local) -> bool
    {
        if (stopped() || !routeSearchHasStackRoom() || !budget.consumeState())
            return false;
        countRouteSearchExpansion(RouteSearchEngine::backward_join);
        // Follow the inverse arcs with the current Crossbar leases.
        // Called for each reachable predecessor of SRC, LOCAL and JOINT.
        const auto visit_node = [&](fpga::CBNodeNameType kind, int node)
        {
            if (kind == fpga::CB_NODE_LOCAL &&
                (blocked_locals.testBit(node) || live.local_busy.nodes.testBit(node)))
                return false;
            if (kind == fpga::CB_NODE_JOINT &&
                (tile.cb.joint_dst_deadend.nodes.testBit(node) ||
                 live.joint_busy.nodes.testBit(node) || reserved.testBit(node)))
                return false;
            if (kind == fpga::CB_NODE_SRC && live.src_busy.nodes.testBit(node))
                return false;
            if (kind == fpga::CB_NODE_DST)
            {
                if (!has_local || offered_dsts.testBit(node) || stopped())
                    return false;
                offered_dsts.setBit(node);
                return visit(node, path);
            }
            const bool crosses_local = has_local || kind == fpga::CB_NODE_LOCAL;
            const int key = (2 * kind + crosses_local) * CB_MAX_NODES + node;
            const size_t level = path ? path->depth + 1 : 1;
            if (!depth.allows(level))
                return false;
            auto [prefix, fresh] = shortest_prefix.try_emplace(key, level);
            if (!fresh && prefix->second <= level)
                return false;
            prefix->second = level;
            auto &mask = kind == CB_NODE_LOCAL ? live.local_busy.nodes :
                         kind == CB_NODE_JOINT ? live.joint_busy.nodes : live.src_busy.nodes;
            const EndpointNodeLease lease{mask, node};
            const CrossbarPath child{{kind, node}, path};
            return self(self, child.bridge, &child, crosses_local);
        };
        // Enumerate the numeric predecessor mask for one node type.
        // Called by the bridge walk for the current typed node.
        const auto visit_row = [&](fpga::CBNodeNameType kind, const CBType::StateTable &rows)
        {
            return visitAllSearchNodes(*tile.cb_type, kind, rows.get(current.node).nodes,
                [&](int node) { return visit_node(kind, node); });
        };
        bool found = false;
        switch (current.type)
        {
        case fpga::CB_NODE_SRC:
            found = visit_row(fpga::CB_NODE_LOCAL, inputs.source_locals) ||
                    visit_row(fpga::CB_NODE_JOINT, inputs.source_joints);
            break;
        case fpga::CB_NODE_LOCAL:
            found = visit_row(fpga::CB_NODE_LOCAL, inputs.local_locals) ||
                    visit_row(fpga::CB_NODE_JOINT, inputs.local_joints) ||
                    visit_row(fpga::CB_NODE_DST, inputs.local_dsts);
            break;
        case fpga::CB_NODE_JOINT:
            found = visit_row(fpga::CB_NODE_LOCAL, inputs.joint_locals) ||
                    visit_row(fpga::CB_NODE_JOINT, inputs.joint_joints) ||
                    visit_row(fpga::CB_NODE_DST, inputs.joint_dsts) ||
                    visit_row(fpga::CB_NODE_SRC, inputs.joint_sources);
            break;
        default:
            break;
        }
        if (!found && budget.states_left && current.type == fpga::CB_NODE_JOINT &&
            !stopped())
            exhausted_joint(current.node);
        return found;
    };

    const EndpointNodeLease departure{live.src_busy.nodes, src};
    return search(search, CrossbarBridge{fpga::CB_NODE_SRC, src}, nullptr, false);
}

// Find an unleased LOCAL between the anchor DST and an outgoing SRC.
// Called by visitAllFastPathsToAnchor().
int findLandingLocalRelay(fpga::Tile &tile, int dst, int src, const NodeMask &blocked_locals)
{
    const auto &cb = *tile.cb_type;
    const auto &locals = cb.dst_local.get(dst).nodes;
    if (locals == NodeMask{})
        return -1;
    return firstSearchNode(cb, fpga::CB_NODE_LOCAL, locals & ~blocked_locals, 0, [&](int local)
    {
        return cb.local_src.get(local).nodes.testBit(src);
    });
}

// Collect free compact departures from this node, allowing LOCAL relays at the anchor.
// Called by hasFreeDstDepartureSrc().
// Each intermediate node has its own adjacency mask to add to the reachable set.
static NodeMask shortLandingSources(fpga::Tile &tile, int dst, const NodeMask &blocked_locals)
{
    const auto &crossbar = *tile.cb_type;
    const auto links = forwardSearchMasks(crossbar, CB_NODE_DST, dst);
    const auto local_relays = links.locals != NodeMask{}
        ? links.locals & ~blocked_locals : NodeMask{};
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

// Check whether a free direct, JOINT or LOCAL departure can reach a resolved SRC.
// Called by visitAllFastPathsToAnchor() before starting a reverse approach.
// Each resolved SRC can accept different relays through live Crossbar nodes.
bool hasFreeDstDepartureSrc(fpga::Tile &tile, int dst, const NodeMask &blocked_locals)
{
    const auto &crossbar = *tile.cb_type;
    const auto links = forwardSearchMasks(crossbar, fpga::CB_NODE_DST, dst);
    if ((links.sources & ~tile.cb.src_busy.nodes) != NodeMask{})
        return true;
    const auto sources = shortLandingSources(tile, dst, blocked_locals);
    return sources.for_each_set_bit([&](int src)
    {
        return !crossbar.dst_by_src.get(src).empty();
    });
}

// Hold the current relay until the rest of the Crossbar path and JUMP return.
// Called by visitAllFastForward(), visitAllFastBackward(), the JOINT stack regression and recursively.
bool withTransitLeases(fpga::CBState &state, const CrossbarPath *path,
                       absl::FunctionRef<bool()> visit)
{
    if (!routeSearchHasStackRoom())
        return false;
    if (!path)
        return visit();
    auto &occupied = path->bridge.type == fpga::CB_NODE_LOCAL ? state.local_busy.nodes :
                     path->bridge.type == fpga::CB_NODE_SRC ? state.src_busy.nodes : state.joint_busy.nodes;
    const EndpointNodeLease lease{occupied, path->bridge.node};
    return withTransitLeases(state, path->previous, visit);
}

// Search from a mapped pin toward any SRC or DST using the live JOINT deadends.
// Called by Moving input and output placement checks and the shared STEP regression.
bool visitAllMappedPinPaths(
    fpga::Tile &tile, int local, LocalSearchDirection direction,
    absl::FunctionRef<bool(const LocalSearchNode &)> available,
    absl::FunctionRef<SearchStep(const LocalNodePath &)> visit, LocalSearchDepth depth)
{
    const auto endpoint = direction == LocalSearchDirection::output ? fpga::CB_NODE_SRC : fpga::CB_NODE_DST;
    return visitAllLocalEndpoints(tile, local, direction, {endpoint, -1}, available, visit, depth,
                               tile.cb.joint_dst_deadend.nodes);
}

// Carry the exact endpoint and lease view into the directional Crossbar search.
// Called by visitAllMappedPinPaths(), Moving and visitAllReplacementPaths().
bool visitAllLocalEndpoints(
    fpga::Tile &tile, int local, LocalSearchDirection direction, LocalEndpointNode endpoint,
    absl::FunctionRef<bool(const LocalSearchNode &)> available,
    absl::FunctionRef<SearchStep(const LocalNodePath &)> visit, LocalSearchDepth depth,
    const NodeMask &deadends)
{
    const MappedPinSearch pin{tile, local, endpoint, available, visit, depth, deadends};
    return direction == LocalSearchDirection::output ? visitAllLocalForward(pin) : visitAllLocalBackward(pin);
}

// Visit shorter LOCAL and JOINT paths before a longer path can mark their shared nodes.
// Called by visitAllLocalForward() and visitAllLocalBackward() for mapped endpoints.
static bool visitAllMappedPinNodes(const MappedPinSearch &request, LocalSearchDirection direction)
{
    const auto &[tile, local, endpoint, available, visit, depth, deadends] = request;
    using namespace fpga;
    if (!tile.cb_type || local < 0 || local >= CB_MAX_NODES)
        return false;
    const bool output = direction == LocalSearchDirection::output;
    const auto engine = output ? RouteSearchEngine::forward_join : RouteSearchEngine::backward_join;
    RouteSearchBudget budget{output ? "localForwardSearch" : "localBackwardSearch"};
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
            // Offer a direct endpoint before descending to another LOCAL or JOINT.
            // Called by predecessor and successor enumeration for this path.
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
            if (output
                ? CrossbarTraversal::visitAllSuccessors(*tile.cb_type, path.node.type, path.node.node, follow)
                : CrossbarTraversal::visitAllPredecessors(*tile.cb_type, path.node.type, path.node.node,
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

using route_detail::ActiveLocalPath;
using route_detail::CrossbarVisits;
using route_detail::ContinuePath;

// Search only the current Crossbar and yield to the caller after all local alternatives fail.
// Called by visitAllPinPaths() and recursively inside the same Crossbar.
template<LocalSearchDirection direction>
static bool visitAllLocalPaths(const LocalPathSearch &search,
                           const LocalNodePath &path, RouteSearchBudget &budget,
                           RouteSearchBudget::ProbeTimer &timer,
                           bool &reached_dst, CrossbarVisits &active, ContinuePath extend)
{
    const auto &node = path.node;
    bool keep = false;
    return active.visit(node, [&]
    {
        if (path.parent)
        {
            if (!search.available(*path.parent, node))
                return false;
            const size_t minimum = search.minimum_remaining ? (*search.minimum_remaining)(node) : 0;
            if (minimum == std::numeric_limits<size_t>::max())
                return false;
            const size_t used = path.parent->size;
            if (used > search.depth.remaining || minimum > search.depth.remaining - used)
            {
                if (search.depth.cutoff)
                    *search.depth.cutoff = true;
                reached_dst = true;
                return false;
            }
            if (!search.assign_sibling_inputs)
            {
                keep = search.depth.remaining == std::numeric_limits<size_t>::max();
                if (!keep)
                {
                    // The active bit still prevents cycles. A later, shorter prefix
                    // can afford a continuation that did not fit on this approach.
                    const int key = node.type * CB_MAX_NODES + node.node;
                    auto [prefix, fresh] = active.shortest_prefix.try_emplace(key, used);
                    if (!fresh && prefix->second <= used)
                        return false;
                    prefix->second = used;
                }
            }
        }
        if (!budget.consumeState() || !routeSearchHasStackRoom() ||
            timer.expired(&budget, search.parent_budget))
        {
            if (search.interrupted)
                *search.interrupted = true;
            return false;
        }
        const auto &current = path.node;
        bool found_dst = current.type == CB_NODE_DST;
        // Give the visitor its own time when it starts a new backward trace.
        // Called when this typed search offers a node to its caller.
        const SearchStep step = [&]
        {
            const RouteSearchBudget::Pause pause{
                found_dst && search.dst_callback_runs_nested_search ? &budget : nullptr};
            return search.enter(path);
        }();
        if (step == SearchStep::done)
            return true;
        if (step == SearchStep::stop)
        {
            reached_dst |= found_dst;
            return false;
        }

        const auto &crossbar = *current.tile->cb_type;
        static const NodeMask no_deadends;
        const auto &joint_deadends = search.check_joint_deadends
            ? current.tile->cb.joint_dst_deadend.nodes : no_deadends;
        const auto *physical_joints = search.physical_target_joints;
        // Check live Landing for a marked JOINT when a free physical DST reaches it.
        // Called for each typed predecessor of the current node.
        const auto visit = [&](CBNodeNameType kind, int id)
        {
            if (physical_joints && kind == CB_NODE_JOINT && joint_deadends.testBit(id) &&
                !physical_joints->testBit(id))
                return false;
            return visitAllLocalPaths<direction>(search, {{current.tile, kind, id}, &path}, budget, timer,
                                  found_dst, active, extend);
        };
        const auto &pruned_deadends = physical_joints ? no_deadends : joint_deadends;
        constexpr bool backward = direction == LocalSearchDirection::input;
        if (backward
            ? CrossbarTraversal::visitAllPredecessors(crossbar, current.type, current.node, visit, pruned_deadends)
            : CrossbarTraversal::visitAllSuccessors(crossbar, current.type, current.node, visit))
            return true;

        if (budget.states_left && extend(path, found_dst))
            return true;
        reached_dst |= found_dst;
        if (budget.states_left)
            search.exhausted(path);
        return false;
    }, &keep);
}

// Explore pin paths in either direction using independent active masks and a root timer.
// Called by visitAllLocalForward() and visitAllLocalBackward() for typed paths.
template<LocalSearchDirection direction>
static bool visitAllPinPaths(const LocalPinWalk &request)
{
    const auto &[search, path, linked] = request;
    if (linked)
        return visitAllLocalPaths<direction>(search, path, linked->budget, linked->timer,
                                         linked->reached_dst, linked->nodes, linked->extend);
    RouteSearchBudget budget{direction == LocalSearchDirection::output
        ? "localForwardSearch" : "localBackwardSearch"};
    if (!path.node.tile || !path.node.tile->cb_type || !RouteSearchBudget::enterSearch(&budget))
        return false;
    bool reached_dst = false;
    RouteSearchBudget::ProbeTimer timer;
    const RouteTileVisit entrance{search.count_root ? path.node.tile : nullptr};
    if (!entrance.accepted)
        return false;
    route_detail::CrossbarVisits active(*path.node.tile->cb_type);
    // Reject repeated nodes and any prefix that would enter a different Crossbar.
    // Called by visitAllPinPaths() and recursively for each parent of the starting node.
    const auto with_prefix = [&](const auto &self, const LocalNodePath &prefix,
                                 absl::FunctionRef<bool()> next) -> bool
    {
        // Mark one existing node before descending through the remainder of the prefix.
        // Called by with_prefix() during local search setup.
        const auto with_node = [&]
        {
            return prefix.node.tile == path.node.tile && active.visit(prefix.node, next);
        };
        return prefix.parent ? self(self, *prefix.parent, with_node) : with_node();
    };
    // No dedicated links are available inside an isolated Crossbar search.
    // Called at the root or after marking its existing prefix.
    const auto start = [&]
    {
        return visitAllLocalPaths<direction>(search, path, budget, timer, reached_dst, active,
            [](const LocalNodePath &, bool &) { return false; });
    };
    const bool joined = path.parent ? with_prefix(with_prefix, *path.parent, start) : start();
    const bool expired = RouteSearchBudget::expired(&budget, search.parent_budget);
    if (expired && search.interrupted)
        *search.interrupted = true;
    return !expired && joined;
}

// Follow successors in one Crossbar, retaining the local path during the JUMP callback.
// Called by visitAllForwardTransit(), visitAllForwardCrossbarPaths(), visitAllLinkedCrossbars(), freeTransitSources(),
// findLocalInputPath(), findConstantInputPath(), findCompactPathToSrc(), pin and component adapters and tests.
bool visitAllLocalForward(const ForwardLocalRequest &request)
{
    constexpr auto direction = LocalSearchDirection::output;
    if (const auto *extension = std::get_if<InputExtension>(&request))
        return reachNearestInput(*extension);
    if (const auto *mask = std::get_if<ReachableSources>(&request))
    {
        const auto &[type, dst, locals, joints, sources] = *mask;
        TransitNodes nodes;
        sources = reachableTransitExits(forwardSearchMasks(type, fpga::CB_NODE_DST, dst),
            transitWordCount(type), locals, joints,
            [&](fpga::CBNodeNameType kind, int node) { return forwardSearchMasks(type, kind, node); },
            [] { return false; }, nodes, nullptr);
        return sources != NodeMask{};
    }
    if (const auto *transit = std::get_if<ForwardRelays>(&request))
        return visitAllRelaysToSrcs(*transit);
    if (const auto *pin = std::get_if<LocalPinWalk>(&request))
        return visitAllPinPaths<direction>(*pin);
    if (const auto *mapped = std::get_if<MappedPinSearch>(&request))
        return visitAllMappedPinNodes(*mapped, direction);
    if (const auto *compact = std::get_if<CompactPinSearch>(&request))
        return visitAllCompactPinPaths(*compact, direction);
    return visitAllLocalComponentArcs(std::get<LocalReachability>(request), direction);
}

// Follow predecessors in one Crossbar and return the reached DST to the waiting caller.
// Called by visitAllBackwardTransit(), visitAllFastBackward(), visitAllLinkedCrossbars(), Landing, Moving, pin and component adapters and tests.
bool visitAllLocalBackward(const BackwardLocalRequest &request)
{
    constexpr auto direction = LocalSearchDirection::input;
    if (const auto *transit = std::get_if<BackwardRelays>(&request))
        return visitAllRelaysToDst(*transit);
    if (const auto *pin = std::get_if<LocalPinWalk>(&request))
        return visitAllPinPaths<direction>(*pin);
    if (const auto *mapped = std::get_if<MappedPinSearch>(&request))
        return visitAllMappedPinNodes(*mapped, direction);
    if (const auto *compact = std::get_if<CompactPinSearch>(&request))
        return visitAllCompactPinPaths(*compact, direction);
    if (const auto *takeoff = std::get_if<TakeoffViaLocal>(&request))
        return visitAllTakeoffLocalRelays(*takeoff);
    return visitAllLocalComponentArcs(std::get<LocalReachability>(request), direction);
}

} // namespace pnr

// Query the compact DST-to-SRC path through the same masks used by the router.
// Called by RouteDesign, RouteDump, routing_test and cb_sharing_test.
bool fpga::CBType::canJump(int dst, int src, int, int &joint, int *first_joint)
{
    const auto path = pnr::findCompactTransitPath(*this, dst, src, {});
    joint = path ? path->joint : -1;
    if (first_joint)
        *first_joint = path ? path->joint2 : -1;
    return path.has_value();
}

// Keep the Crossbar's exact output-query interface on the shared local search.
// Used in cb_sharing_test.cpp, incremental_constant_packing.cpp, incremental_landing_packing.cpp and routing_test.cpp.
bool fpga::CBType::canOut(int local, int src, int, int &joint, int *first_joint)
{
    const auto path = pnr::findLocalPinPath(*this, pnr::LocalSearchDirection::output,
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
    const auto path = pnr::findLocalPinPath(*this, pnr::LocalSearchDirection::input,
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
    return pnr::hasFreeTakeoff(*this, local);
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
