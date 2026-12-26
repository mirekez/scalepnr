#include "LocalSearch.h"
#include <absl/container/inlined_vector.h>
#include "RouteEndpoints.h"
#include "ActiveReversePath.h"
#include "InputRepairBudget.h"
#include "RouteDiagnostic.h"
#include "RouteTileVisit.h"
#include "TraceRouteCommon.h"

#include <algorithm>
#include <unordered_map>
#include <unordered_set>

#include "Tile.h"
#include "RouteSearchBudget.h"
#include "RouteSearchStack.h"
#include "SearchNodeMask.h"

namespace pnr
{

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

NodeMask freeTransitSources(fpga::Tile &tile, int dst)
{
    auto &type = *tile.cb_type;
    type.ensureDerivedMasks();
    const auto reserved_joints = fpga::packedInputJointReservations(tile);
    return freeTransitSources(type, dst, blockedTransitLocals(tile), tile.cb.joint_busy.nodes | reserved_joints)
        & ~tile.cb.src_busy.nodes;
}
// Exclude live leases and packed inputs from the SRCs reachable at a retained DST.
// Called by countAvailableForkExits() before ranking Fanout branch points.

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

} // namespace pnr
