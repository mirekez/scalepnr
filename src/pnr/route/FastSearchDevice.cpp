#include "RouteDiagnostic.h"
#include "RouteEndpoints.h"
#include "RouteSearchBudget.h"
#include "RouteSearchStack.h"
#include "RouteTaskTiming.h"
#include "InputRepairBudget.h"
#include "RouteHelpers.h"
#include "FastSearch.h"
#include "JumpEncoding.h"
#include "Tile.h"
#include "TraceRouteCommon.h"
#include "FastSearchTree.h"
#include <deque>

#include <absl/container/flat_hash_set.h>

namespace pnr
{
using namespace fpga;

bool visitForwardJumpTargets(const Device &device, const Tile &tile, int src,
                             absl::FunctionRef<bool(const TileJumpTarget &)> visit,
                             absl::FunctionRef<bool()> stopped)
{
    if (!tile.cb_type || src < 0 || src >= CB_MAX_NODES)
        return false;
    if (device.hasResolvedJumpTables())
    {
        for (const auto &jump : tile.cb_type->dst_by_src.get(src))
        {
            if (stopped())
                return false;
            auto *destination = device.getTile(tile.coord + jump.delta);
            if (visit({destination, jump.node, src, jump.wire.str()}))
                return true;
        }
        return false;
    }
    // Synthetic grids and partially loaded devices may still have Crossbar-relative offsets.
    Device::JumpTargetCursor cursor;
    TileJumpTarget target;
    while (!stopped() && device.nextJumpTarget(tile, src, cursor, target))
        if (visit(target))
            return true;
    return false;
}
// Resolve one SRC and offer each JUMP target to the caller before advancing.
// Called by trace, endpoint, Moving and replacement searches, visitForwardTileNeighbors(), visitClockTreeEdges() and the JUMP table tests.
// Multiple targets of a single SRC have different occupancy and route continuations.

void visitForwardTileNeighbors(const Device &device, const Tile &tile,
                               absl::FunctionRef<void(const Tile *)> visit)
{
    if (const auto neighbors = device.routingTileNeighbors(tile))
    {
        for (const auto *arrival : neighbors->jumps)
            visit(arrival);
        for (const auto *arrival : neighbors->locals)
            visit(arrival);
        return;
    }
    if (!tile.cb_type)
        return;
    for (const auto &[src, links] : tile.cb_type->dst_by_src.values)
        visitForwardJumpTargets(device, tile, src, [&](const TileJumpTarget &arrival)
        {
            visit(arrival.tile);
            return false;
        }, [] { return false; });
    for (const auto &[local, links] : tile.cb_type->local_by_local.values)
        device.visitLocalTargets(tile, local, [&](const TileLocalTarget &arrival)
        {
            visit(arrival.tile);
            return false;
        });
}
// Visit exact Tile neighbors through indexed or explicitly resolved physical links.
// Called by TraceRouteBackward::run() to bound the minimum number of Tile transitions.
// Different mappings reach distinct Tiles, which a Crossbar node mask cannot identify.

bool visitClockTreeEdges(const Device &device, const TreeSearchNode &node,
                         absl::FunctionRef<bool(const TreeSearchNode &)> visit)
{
    if (!node.tile || !node.tile->cb_type || node.value < 0)
        return false;
    if (visitAdjacentLocalNodes(*node.tile->cb_type, LocalSearchDirection::output, {node.type, node.value},
            [&](CBNodeNameType kind, int id) { return visit({node.tile, kind, id}); }, true))
        return true;
    if (node.type == CB_NODE_LOCAL)
        return device.visitLocalTargets(*node.tile, node.value, [&](const TileLocalTarget &target)
        {
            return visit({target.tile, target.node_type, target.node});
        });
    if (node.type != CB_NODE_SRC)
        return false;
    return visitForwardJumpTargets(device, *node.tile, node.value, [&](const TileJumpTarget &target)
    {
        return target.tile && target.dst_node >= 0 && visit({target.tile, CB_NODE_DST, target.dst_node});
    }, [] { return false; });
}
// Offer each outgoing clock arc immediately, preserving the local-first tree order.
// Called by searchClockTree(), extendTree() and routeTaskTree().

bool searchClockTree(const Device &device, std::span<const TreeSearchNode> roots,
                     absl::FunctionRef<SearchStep(const TreeSearchNode &)> reached,
                     absl::FunctionRef<bool(const TreeSearchNode &, const TreeSearchNode &)> admit)
{
    std::deque<TreeSearchNode> frontier(roots.begin(), roots.end());
    while (!frontier.empty())
    {
        const auto current = frontier.front();
        frontier.pop_front();
        const auto step = reached(current);
        if (step == SearchStep::done)
            return true;
        if (step == SearchStep::stop)
            continue;
        visitClockTreeEdges(device, current, [&](const TreeSearchNode &next)
        {
            if (admit(current, next))
                frontier.push_back(next);
            return false;
        });
    }
    return false;
}
// Search all clock roots in one call with the caller's parent and lease checks.
// Called by extendTree() and routeTaskTreeBatch().
// The nearest target can be reached from any root, so all nodes at each distance precede the next layer.

bool searchForwardCrossbar(const LocalSearchNode &from, Coord angle,
                           const NodeMask &busy, const NodeMask &excluded,
                           bool exact_first, bool direct_only, LocalSearchDepth depth,
                           absl::FunctionRef<DepartureResult(int, const CrossbarPath *, bool, bool)> depart,
                           std::optional<absl::FunctionRef<bool(int)>> terminal,
                           absl::FunctionRef<bool()> stopped,
                           const fpga::CBState *view,
                           std::optional<absl::FunctionRef<bool(int)>> allow_bridge)
{
    auto &tile = *from.tile;
    const auto &type = *tile.cb_type;
    const auto masks = forwardSearchMasks(type, from.type, from.node);
    const auto direct = [&](bool exact)
    {
        const auto sources = masks.sources & ~busy & ~excluded;
        auto untried = sources;
        return visitSourcesByAngle(type, angle, sources, [&](int src)
        {
            untried.clearBit(src);
            return depart(src, nullptr, exact, untried != NodeMask{}) == DepartureResult::accepted;
        }, stopped);
    };
    // Offer other physical targets of the exact SRC during the ordinary pass.
    // Called by searchForwardCrossbar() for exact and general departures.
    if (from.type == CB_NODE_SRC)
    {
        if (!stopped() && depart(from.node, nullptr, false, false) == DepartureResult::accepted)
            return true;
    }
    else if ((exact_first && direct(true)) || direct(false))
        return true;
    if (direct_only || stopped())
        return false;
    bool terminal_accepted = false;
    if (terminal && visitSearchNodes(type, CB_NODE_LOCAL,
            masks.locals & ~(tile.cb.local_busy.nodes | tile.pin_state.leased_nodes),
            [&](int local)
            {
                if (stopped())
                    return true;
                terminal_accepted = (from.type != CB_NODE_LOCAL || from.node != local) && (*terminal)(local);
                return terminal_accepted;
            }))
        return terminal_accepted;
    if (type.dst_by_src.values.empty())
        return false;
    const auto &state = view ? *view : tile.cb;
    return visitForwardTransit(type, angle, from.type, from.node, blockedTransitLocals(tile, view),
        state.joint_busy.nodes | packedInputJointReservations(tile), busy | excluded,
        [&](int src, const CrossbarPath *path)
        {
            const auto result = depart(src, path, false, false);
            if (result != DepartureResult::change_path)
                return result == DepartureResult::accepted;
            for (auto *step = path; step && !stopped(); step = step->previous)
            {
                auto locals = blockedTransitLocals(tile, view);
                auto joints = state.joint_busy.nodes | packedInputJointReservations(tile);
                (step->bridge.type == CB_NODE_LOCAL ? locals : joints).setBit(step->bridge.node);
                if (visitBridgedSources(type, from.type, from.node, locals, joints, angle, {},
                        [&](int exit, const CrossbarPath *alternative)
                        {
                            return depart(exit, alternative, false, false) == DepartureResult::accepted;
                        }, stopped, std::nullopt, depth, src))
                    return true;
            }
            return false;
        }, stopped, CrossbarTransit::bridged, allow_bridge, depth);
        // Exclude one conflicting relay only when a Landing depended on that path.
        // Called by visitBridgedSources() through the bridged departure search.
        // Each relay exclusion can expose a different internal path to the same SRC.
}
// Trace from a live or projected arrival with the same heading and STEP across LOCALs.
// Called by TraceRouteForward::traceForwardPath().

bool visitTakeoffJumps(Tile &tile, CBNodeNameType kind, int node, Coord aim,
                       absl::FunctionRef<bool()> stopped,
                       absl::FunctionRef<TakeoffDecision(const Wire &, Tile &)> visit,
                       const NodeMask &reserved_joints, int overshoot_tiles)
{
    const Coord angle = aim.x >= 0 && aim.y >= 0 ? aim - tile.coord : Coord{0, 0};
    return visitTakeoffSources(tile, kind, node, angle, {}, -1, stopped, [&](int src, LocalPath path)
    {
        auto decision = TakeoffDecision::skip;
        visitForwardJumpTargets(Device::current(), tile, src, [&](const TileJumpTarget &target)
        {
            if (!target.tile || !target.tile->cb_type || target.dst_node < 0 ||
                jumpOvershootsTarget(tile.coord, target.tile->coord, aim, overshoot_tiles) ||
                (kind == fpga::CB_NODE_DST && target.tile == &tile && target.dst_node == node))
                return false;
            Wire takeoff;
            takeoff.from = tile.coord;
            takeoff.to = target.tile->coord;
            takeoff.local = node;
            takeoff.jump = src;
            takeoff.route_jump = target.jump_node;
            takeoff.dst = target.dst_node;
            takeoff.joint = path.joint;
            takeoff.joint2 = path.joint2;
            takeoff.pos = kind == fpga::CB_NODE_DST ? route_detail::ROUTE_POS_FORK : route_detail::ROUTE_POS_SOURCE;
            takeoff.owns_dst = kind != fpga::CB_NODE_DST;
            if (const auto *name = tile.cb_type->nodeName(kind, node))
                takeoff.from_wire_name = *name;
            takeoff.src_wire_name = srcWireName(tile, kind, node, src, path.joint,
                                                std::string(takeoff.from_wire_name));
            takeoff.dst_wire_name = target.dst_wire;
            decision = visit(takeoff, *target.tile);
            return decision != TakeoffDecision::skip;
        }, stopped);
        // Materialize the exact Takeoff selected by selectTakeoffPath().
        // Called by visitForwardJumpTargets() while its departure remains active.
        return decision;
    }, reserved_joints);
}
// Resolve each Takeoff in angle order until the caller accepts a route or cancels.
// Called by sinkMoving(), traceMovingConnectionImpl(), routeFanoutConnection() and ForwardJoinSearch::blockedStart(), with calls in case42().
// One SRC can have several Tile targets with different reachability and occupancy.

bool searchBackwardCrossbar(const LocalSearchNode &from, const BackwardCrossbarMasks &masks,
                            const DirectionMasks *directions, Coord angle, int preferred,
                            const NodeMask &blocked_locals, const NodeMask &blocked_joints,
                            absl::FunctionRef<bool(int, const CrossbarPath *)> visit,
                            absl::FunctionRef<bool()> stopped, CrossbarTransit transit,
                            LocalSearchDepth depth, const BackwardResolveIndex &index, RouteSearchBudget *budget)
{
    auto &tile = *from.tile;
    if (preferred >= 0 && !stopped() && visit(preferred, nullptr))
        return true;
    if (visitBackwardTransit(*tile.cb_type, masks, directions, angle, from.node,
            blocked_locals, blocked_joints, [&](int dst, const CrossbarPath *path)
            {
                return dst != preferred && visit(dst, path);
            }, stopped, transit, depth))
        return true;
    if (transit == CrossbarTransit::bridged && !stopped())
    {
        const auto unchecked = masks.source_joints.get(from.node).nodes & ~blocked_joints;
        visitSearchNodes(*tile.cb_type, CB_NODE_JOINT, unchecked, [&](int joint)
        {
            if (stopped())
                return true;
            if (masks.joint_dsts.get(joint).nodes == NodeMask{})
                markJointDstDeadend(tile, joint, &index, budget);
            return false;
        });
    }
    return false;
}
// Run each reverse continuation inside the active SRC scan, including the retained preference.
// Called by TraceRouteBackward::traceBackwardPath() for direct and bridged transit.

} // namespace pnr

namespace pnr
{
bool searchBackwardComponent(BackwardResolveIndex &index, const LocalSearchNode &from,
                             LandingLinks links, VisitComponentNode enter, CheckComponentLink follow,
                             size_t jumps, size_t max_jumps)
{
    auto &tile = *from.tile;
    if (!tile.cb_type || from.node < 0 || from.node >= CB_MAX_NODES)
        return false;
    const auto follow_links = [&](fpga::CBNodeNameType type, int node)
    {
        if (jumps >= max_jumps)
            return false;
        bool done = false;
        visitBackwardPhysicalSources(index, tile.coord, type, node,
            [&](fpga::Coord at, fpga::CBNodeNameType before, int input)
            {
                if (done)
                    return;
                auto child_links = links;
                const auto action = follow({&tile, type, node}, at, before, child_links);
                if (action != SearchStep::expand)
                {
                    done = action == SearchStep::done;
                    return;
                }
                if (auto *source = fpga::Device::current().getTile(at.x, at.y))
                    done = searchBackwardComponent(index, {source, before, input}, child_links, enter, follow,
                                                   jumps + (before == fpga::CB_NODE_SRC), max_jumps);
            });
        return done;
    };
    // A rejected child leaves the link status of its siblings unchanged.
    // Called by traverseLocalNodes() after traversing the Crossbar predecessors of a node.
    return traverseLocalNodes(*tile.cb_type, LocalSearchDirection::input, from.type, from.node,
        [&](fpga::CBNodeNameType kind, int id) { return enter(tile, kind, id, links, jumps); }, follow_links);
}
// Traverse a free component through the same blocking local and physical predecessor calls.
// Called by traceMovingConnectionImpl(), fastSearchCanReachStart(), fastSearchToTakeoffAnchor(), searchReplacementPath() and recursively.

bool fastSearchCanReachStart(BackwardResolveIndex &index, fpga::Tile &sink,
                             fpga::CBNodeNameType target_type, const NodeMask &targets,
                             std::span<const RouteStartNode> starts, size_t &work_left,
                             absl::FunctionRef<bool()> cancelled)
{
    using namespace fpga;
    RouteEndpoints::prepareBackwardTrace(index);
    if (!index.completeTopology())
        return true;

    using Node = std::tuple<Tile *, int, CBNodeNameType>;
    const absl::flat_hash_set<Node> origins(starts.begin(), starts.end());
    RoutePlacementBounds corridor{sink.coord, sink.coord};
    bool retained_return = false;
    for (const auto &[tile, node, type] : starts)
    {
        const auto at = tile->coord;
        corridor.minimum.x = std::min(corridor.minimum.x, at.x);
        corridor.minimum.y = std::min(corridor.minimum.y, at.y);
        corridor.maximum.x = std::max(corridor.maximum.x, at.x);
        corridor.maximum.y = std::max(corridor.maximum.y, at.y);
        retained_return |= tile == &sink && type == CB_NODE_DST;
    }
    const int overshoot = retained_return ? held_route_overshoot_tiles : route_overshoot_tiles;
    corridor.minimum = corridor.minimum - Coord{overshoot, overshoot};
    corridor.maximum = corridor.maximum + Coord{overshoot, overshoot};
    absl::flat_hash_set<Node> visited;
    const size_t limit = std::min(work_left, route_detail::full_search_states_per_hop);
    RouteSearchBudget budget{"fastSearchCanReachStart", limit};
    const auto enter = [&](Tile &tile, CBNodeNameType type, int node, LandingLinks, size_t)
    {
        const Node key{&tile, node, type};
        if (origins.contains(key))
            return SearchStep::done;
        const bool retained = target_type == CB_NODE_DST && &tile == &sink &&
                              type == CB_NODE_DST && targets.testBit(node);
        if (visited.contains(key) || (!retained && (RouteEndpoints::terminalMask(tile, type).testBit(node) ||
            (type == CB_NODE_LOCAL && tile.isPinNodeLeased(node)))))
            return SearchStep::stop;
        if (cancelled() || !routeSearchHasStackRoom() ||
            !RouteSearchBudget::enterSearch(&budget) || !budget.consumeState())
            return SearchStep::done;
        visited.insert(key);
        countRouteSearchExpansion(RouteSearchEngine::backward_join);
        return SearchStep::expand;
    };
    // Stop on any retained start or when the remaining budget cannot prove disconnection.
    // Called by searchBackwardComponent() for the reverse connectivity check.
    const auto follow = [&](const LocalSearchNode &from, Coord at, CBNodeNameType before, LandingLinks &)
    {
        const auto to = from.tile->coord;
        // A moved output may use any mapped Takeoff. Avoid pruning its paths
        // with a corridor aimed at a different driver Tile.
        if (target_type == CB_NODE_DST)
            return SearchStep::expand;
        // An external LOCAL can change the start of the return to this Crossbar.
        if (retained_return && before == CB_NODE_LOCAL && at != to)
            return SearchStep::done;
        if (!corridor.contains(at) || jumpOvershootsTarget(at, to, sink.coord, overshoot))
            return SearchStep::stop;
        return SearchStep::expand;
    };
    // Restrict incoming JUMPs to the widest corridor available to these starts.
    // Called by searchBackwardComponent() before changing Tiles.
    const bool possible = targets.for_each_set_bit([&](int node)
    {
        return searchBackwardComponent(index, {&sink, target_type, node}, LandingLinks::jumps, enter, follow);
    });
    work_left -= limit - budget.states_left;
    return possible || cancelled() || RouteSearchBudget::expired(&budget);
}
// Rule out a free connection only after exhausting the incoming paths to every target.
// Called by TraceRouteForward::run(), RouteDesign::routeFanoutConnection() and MovedSourceTrunks::planReconnections().

} // namespace pnr
