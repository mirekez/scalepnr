#include "RouteDump.h"
#include "RouteRepair.h"
#include "FastSearch.h"
#include "FullSearch.h"
#include "RouteDiagnostic.h"
#include "RouteHelpers.h"
#include "Device.h"
#include "Docking.h"
#include "LocalSearch.h"
#include "InputRepairBudget.h"
#include "RouteSource.h"
#include "RouteTileVisit.h"
#include "Tile.h"
#include "TraceRouteBackward.h"
#include "TraceRouteCommon.h"
#include "TraceRouteForward.h"
#include "Wire.h"

#include <absl/container/flat_hash_map.h>
#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <format>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <map>
#include <memory>
#include <ostream>
#include <set>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>

// Routing and diagnostics for retained prefixes, GAPs, and routed islands.

using namespace fpga;
using pnr::sameCoord;

thread_local RepairStatistics RouteRepair::statistics;

// Return the accumulated repair counters and phase timings.
// Used in basic_grounding_detour.cpp, destination_direct_move.cpp, fanout_complete_input.cpp,
// fanout_gap_replay.cpp, moving_local_gap_routing.cpp, moving_test.cpp, recursive_moving.cpp and
// route_region_replay.cpp.
const RepairStatistics &fpga::repairStatistics()
{
    return RouteRepair::statistics;
}

// Reset accumulated route-repair counters and phase timings.
// Used in basic_grounding_detour.cpp, destination_direct_move.cpp, fanout_complete_input.cpp,
// fanout_gap_replay.cpp, moving_local_gap_routing.cpp, moving_test.cpp, recursive_moving.cpp and
// route_region_replay.cpp.
void fpga::resetRepairStatistics()
{
    RouteRepair::statistics = {};
}

// Print accumulated repair statistics when repair profiling is enabled.
// Called by RouteDesign::failRouting(), RouteDesign::resetRouteProgressWatchdog() and RouteDesign::routeDesign(), with calls in fanout_gap_replay.cpp.
// Each counter and phase duration has a distinct label and numeric value to print.
void fpga::printRepairStatistics(std::ostream &out, std::string_view context)
{
    if (!std::getenv("SCALEPNR_PROFILE_REPAIR"))
        return;
    out << "REPAIR_TOTAL context=" << std::quoted(std::string(context));
    for (size_t i = 0; i < RouteRepair::statistics.counters.size(); ++i)
        out << ' ' << repairCounterNames[i] << '='
            << RouteRepair::statistics.counters[i];
    for (size_t i = 0; i < RouteRepair::statistics.seconds.size(); ++i)
        out << ' ' << repairPhaseNames[i]
            << "_s=" << RouteRepair::statistics.seconds[i];
    out << '\n';
}

namespace
{
// Check whether another binding uses this terminal or retained island entry.
// Called by RouteRepair::repairFromSource(), auditRouteReachability(), groundFromSiblingLanding(), privateGroundingJoints() and repairFromRetainedFork().
// Each registered binding can refer to the same node through different wire fragments.
bool repairBoundaryIsUnshared(
    rtl::Net &net, size_t index, Tile &tile, fpga::CBNodeNameType kind, int node)
{
    std::unordered_set<rtl::Net *> nets{&net};
    for (const auto &ref : tile.routedNets)
        if (ref.peer)
            nets.insert(ref.peer);
    for (const auto &ref : tile.routed_bindings)
        if (ref.net)
            nets.insert(ref.net);
    for (auto *n : nets)
        for (size_t i = 0; i < n->routes.size(); ++i)
        {
            if (n == &net && i == index)
                continue;
            const auto *other = routeBindingStorage(n->routes[i]);
            if (other && routeUsesNode(*other, tile, kind, node, false, false))
                return false;
        }

    return true;
}

} // namespace

// Check physical reachability from the route's source pin to its sink pin.
// Called by auditNetRouteReachability() and auditUnroutedReachability().
static bool auditRouteReachability(rtl::Net &net, size_t binding_index,
                                   const rtl::NetRouteBinding &binding,
                                   const std::vector<Wire> *route,
                                   std::ostream &out, bool preserve_inputs,
                                   size_t max_states)
{
    if (!route || route->empty() ||
        route->front().type != Wire::WIRE_TILE_PIN ||
        route->back().type != Wire::WIRE_TILE_PIN)
        return false;
    using Node = std::tuple<int, int, int, int>;
    auto node = [](Coord c, int kind, int id)
    { return Node{c.x, c.y, kind, id}; };
    auto &device = Device::current();
    const Node sink =
        node(route->back().from, CB_NODE_LOCAL, route->back().local);
    auto same_source = [&](const rtl::NetRouteBinding &b)
    {
        return rtl::sameRouteSource(b.from, b.from_port, binding.from,
                                    binding.from_port);
    };

    auto print_node = [&](const Node &n)
    {
        auto [x, y, kind, id] = n;
        out << "tile=" << x << ',' << y << " kind=" << kind << " node=" << id;
    };

    // Recover physical input arcs, including replicas and downstream islands.
    // A same-source busy bit is not permission to short two distinct inputs.
    std::map<Node, std::set<Node>> inputs;
    std::unordered_set<rtl::Net *> nets{&net};
    for (auto &tile : device.tile_grid)
        for (auto &ref : tile.routedNets)
            if (ref.peer)
                nets.insert(ref.peer);
    for (auto *n : nets)
        for (auto &b : n->routes)
        {
            if (!same_source(b))
                continue;
            const auto *wires = routeBindingStorage(b);
            if (!wires)
                continue;
            for (size_t i = 0; i < wires->size(); ++i)
            {
                const auto &w = (*wires)[i];
                if (w.type == Wire::WIRE_ROUTE_EDGE)
                {
                    inputs[node(w.to, w.to_node_type, w.to_node)].insert(
                        node(w.from, w.from_node_type, w.from_node));
                }

                else if (w.type == Wire::WIRE_CROSSBAR)
                {
                    Node previous =
                        node(w.from, w.pos == 0 ? CB_NODE_LOCAL : CB_NODE_DST,
                             w.local);
                    auto arc = [&](Node next)
                    {
                        inputs[next].insert(previous);
                        previous = next;
                    };

                    if (w.joint2 >= 0)
                        arc(node(w.from, CB_NODE_JOINT, w.joint2));
                    if (w.joint >= 0)
                        arc(node(w.from, CB_NODE_JOINT, w.joint));
                    if (w.jump >= 0)
                    {
                        arc(node(w.from, CB_NODE_SRC, w.jump));
                        arc(node(w.to, CB_NODE_DST, w.dst));
                    }

                    else if (i + 1 < wires->size() &&
                             (*wires)[i + 1].type == Wire::WIRE_TILE_PIN)
                    {
                        arc(node((*wires)[i + 1].from, CB_NODE_LOCAL,
                                 (*wires)[i + 1].local));
                    }

                }

            }

        }

    struct Lease
    {
        bool busy = false, foreign = false, private_sink = false;
        std::string owners;
    };

    std::map<Node, Lease> leases;
    auto lease = [&](const Node &n) -> const Lease &
    {
        auto [it, inserted] = leases.try_emplace(n);
        if (!inserted)
            return it->second;
        auto [x, y, kind, id] = n;
        auto *tile = device.getTile(x, y);
        auto &l = it->second;
        if (!tile || !tile->cb_type || id < 0)
        {
            l.foreign = true;
            return l;
        }

        switch (kind)
        {
        case CB_NODE_LOCAL:
            l.busy =
                tile->cb.local_busy.local.testBit(id) || tile->isPinNodeLeased(id);
            break;
        case CB_NODE_DST:
            l.busy = tile->cb.dst_busy.jump.testBit(id);
            break;
        case CB_NODE_SRC:
            l.busy = tile->cb.src_busy.jump.testBit(id);
            break;
        case CB_NODE_JOINT:
            l.busy = tile->cb.joint_busy.jump.testBit(id);
            break;
        default:
            l.foreign = true;
            return l;
        }

        if (!l.busy)
            return l;
        const auto owners =
            findNetOwnersByNode(*tile, static_cast<CBNodeNameType>(kind), id);
        l.foreign = owners.empty();
        for (const auto &ref : owners)
        {
            if (!l.owners.empty())
                l.owners += ';';
            l.owners += ref.net->name + ":" + std::to_string(ref.binding_index);
            l.foreign |= !same_source(ref.net->routes[ref.binding_index]);
        }

        if (binding_index < net.routes.size() && !l.foreign &&
            (n == sink || (kind == CB_NODE_JOINT && x == std::get<0>(sink) &&
                           y == std::get<1>(sink))))
            l.private_sink = std::all_of(
                owners.begin(), owners.end(),
                [&](const auto &ref)
                {
                    return ref.net == &net && ref.binding_index == binding_index;
                }) && repairBoundaryIsUnshared(
                net, binding_index, *tile, static_cast<CBNodeNameType>(kind),
                id);
        return l;
    };

    const Node source =
        node(route->front().from, CB_NODE_LOCAL, route->front().local);
    std::vector<Node> goals;
    for (const auto &w : *route)
        if (w.type == Wire::WIRE_GAP)
            goals.push_back(node(w.to, w.to_node_type, w.to_node));
    if (std::find(goals.begin(), goals.end(), sink) == goals.end())
        goals.push_back(sink);

    struct Step
    {
        Node node;
        int parent;
    };

    std::vector<Step> steps{{source, -1}};
    std::map<Node, int> seen{{source, 0}};
    std::vector<int> reached(goals.size(), -1);
    size_t foreign = 0, conflicting_input = 0, packed = 0;
    bool limited = false;
    out << "SOURCE_REACH begin net=" << net.name << " binding=" << binding_index
        << " preserve_inputs=" << preserve_inputs
        << " max_states=" << max_states << '\n';
    out.flush();
    for (size_t i = 0; i < steps.size(); ++i)
    {
        const Node current = steps[i].node;
        for (size_t g = 0; g < goals.size(); ++g)
            if (current == goals[g])
                reached[g] = i;
        if (std::all_of(reached.begin(), reached.end(),
                        [](int r) { return r >= 0; }))
            break;
        auto [x, y, kind, id] = current;
        auto *tile = device.getTile(x, y);
        if (!tile || !tile->cb_type)
            continue;
        const auto &cb =
            *tile->cb_type; // const tables: no lazy insertions into topology
        auto add = [&](Node next)
        {
            const auto [nx, ny, nkind, nid] = next;
            if (nkind == CB_NODE_JOINT ||
                (nkind == CB_NODE_LOCAL && next != sink && next != source))
            {
                auto *at = device.getTile(nx, ny);
                if (!at || !at->cb_type)
                    return;
                const bool terminal =
                    nx == std::get<0>(sink) && ny == std::get<1>(sink);
                const auto reserved = packedInputJointReservations(
                    *at, terminal ? binding.to : nullptr,
                    terminal ? binding.to_port : std::string{});
                if ((nkind == CB_NODE_JOINT && reserved.testBit(nid)) ||
                    (nkind == CB_NODE_LOCAL &&
                     at->input_local_reservations.count(nid)))
                {
                    ++packed;
                    return;
                }

            }

            const auto &l = lease(next);
            if (l.foreign)
            {
                ++foreign;
                return;
            }

            if (preserve_inputs && l.busy && !l.private_sink)
            {
                auto old = inputs.find(next);
                if (old != inputs.end() &&
                    (old->second.size() != 1 || !old->second.count(current)))
                {
                    ++conflicting_input;
                    return;
                }

            }

            if (seen.count(next))
                return;
            if (steps.size() >= max_states)
            {
                limited = true;
                return;
            }

            seen[next] = steps.size();
            steps.push_back({next, static_cast<int>(i)});
        };

        auto mask = [&](const NodeMask &bits, int to_kind)
        {
            bits.for_each_set_bit(
                [&](int to)
                {
                    add(Node{x, y, to_kind, to});
                    return false;
                });
        };

        switch (kind)
        {
        case CB_NODE_LOCAL:
            mask(cb.local_src[id].jump, CB_NODE_SRC);
            mask(cb.local_joint[id].joint, CB_NODE_JOINT);
            mask(cb.local_local[id].local, CB_NODE_LOCAL);
            for (const auto &t : device.resolveLocalTargets(*tile, id))
                if (t.tile)
                    add(node(t.tile->coord, t.node_type, t.node));
            break;
        case CB_NODE_DST:
            mask(cb.dst_src[id].jump, CB_NODE_SRC);
            mask(cb.dst_joint[id].joint, CB_NODE_JOINT);
            mask(cb.dst_local[id].local, CB_NODE_LOCAL);
            break;
        case CB_NODE_JOINT:
            mask(cb.joint_src[id].jump, CB_NODE_SRC);
            mask(cb.joint_joint[id].joint, CB_NODE_JOINT);
            mask(cb.joint_local[id].local, CB_NODE_LOCAL);
            break;
        case CB_NODE_SRC:
            mask(cb.src_joint[id].joint, CB_NODE_JOINT);
            for (const auto &t : device.resolveJumpTargets(*tile, id))
                if (t.tile && t.dst_node >= 0)
                    add(node(t.tile->coord, CB_NODE_DST, t.dst_node));
            break;
        }

    }

    out << "SOURCE_REACH end states=" << steps.size() << " limited=" << limited
        << " foreign_rejections=" << foreign
        << " input_rejections=" << conflicting_input
        << " packed_rejections=" << packed << '\n';
    // A bounded router's frontier is not the whole free component. Preserve
    // witnesses from this independent audit before its temporary state goes
    // away, so a failed sink does not hide reachable Grounding approaches.
    int closest = 0, closest_distance = std::numeric_limits<int>::max();
    std::map<std::pair<int, int>, std::pair<size_t, int>> region;
    for (size_t i = 0; i < steps.size(); ++i)
    {
        const auto [x, y, kind, id] = steps[i].node;
        const int distance = std::max(std::abs(x - std::get<0>(sink)),
                                      std::abs(y - std::get<1>(sink)));
        if (distance < closest_distance)
        {
            closest_distance = distance;
            closest = i;
        }

        if (distance <= GROUNDING_RADIUS)
        {
            auto [it, inserted] =
                region.try_emplace({x, y}, std::pair<size_t, int>{0, int(i)});
            ++it->second.first;
            // Prefer a reached DST over an internal bridge as the Tile witness.
            if (kind == CB_NODE_DST &&
                std::get<2>(steps[it->second.second].node) != CB_NODE_DST)
                it->second.second = i;
        }

    }

    out << "SOURCE_CLOSEST distance=" << closest_distance << ' ';
    print_node(steps[closest].node);
    out << " grounding_tiles=" << region.size() << '\n';
    auto witness = [&](int end, const char *tag)
    {
        std::vector<int> path;
        for (int p = end; p >= 0; p = steps[p].parent)
            path.push_back(p);
        std::reverse(path.begin(), path.end());
        for (size_t p = 0; p < path.size(); ++p)
        {
            out << tag << " step=" << p << ' ';
            print_node(steps[path[p]].node);
            out << '\n';
        }

    };

    witness(closest, "SOURCE_CLOSEST_PATH");
    for (const auto &[coord, entry] : region)
    {
        out << "SOURCE_REGION tile=" << coord.first << ',' << coord.second
            << " states=" << entry.first << " witness=" << entry.second << '\n';
        witness(entry.second, "SOURCE_REGION_PATH");
    }

    for (size_t g = 0; g < goals.size(); ++g)
    {
        out << "SOURCE_GOAL goal=" << g << " reached=" << (reached[g] >= 0)
            << ' ';
        print_node(goals[g]);
        out << '\n';
        if (reached[g] < 0)
            continue;
        std::vector<int> path;
        for (int p = reached[g]; p >= 0; p = steps[p].parent)
            path.push_back(p);
        std::reverse(path.begin(), path.end());
        for (size_t p = 0; p < path.size(); ++p)
        {
            const auto &n = steps[path[p]].node;
            const auto &l = lease(n);
            out << "SOURCE_PATH goal=" << g << " step=" << p << ' ';
            print_node(n);
            out << " busy=" << l.busy << " foreign=" << l.foreign
                << " owners=" << l.owners << '\n';
        }

    }

    out.flush();
    for (size_t g = 0; g < goals.size(); ++g)
        if (goals[g] == sink && reached[g] >= 0)
            return true;
    return false;
}

// Read-only whole-source diagnostic.
// Called by RouteDesign::failRouting() and RouteRepair::run(), with calls in fanout_gap_replay.cpp,
// fanout_shared_input_repair.cpp, fanout_shared_terminal_gap.cpp, fanout_source_priority.cpp,
// moving_local_gap_routing.cpp and source_boundary_restarts.cpp.
bool fpga::auditNetRouteReachability(rtl::Net &net, size_t binding_index,
                                     std::ostream &out, bool preserve_inputs,
                                     size_t max_states)
{
    if (binding_index >= net.routes.size())
        return false;
    auto &binding = net.routes[binding_index];
    return auditRouteReachability(net, binding_index, binding,
                                  routeBindingStorage(binding), out,
                                  preserve_inputs, max_states);
}

// Same read-only search for a task which has no stored route yet.
// Called by RouteDesign::failRouting() and auditMovingInputFailure(), with calls in basic_detour.cpp,
// basic_free_detour.cpp, basic_grounding_detour.cpp, basic_local_templates.cpp, basic_search_budget.cpp,
// basic_transit_local.cpp, fanout_gap_replay.cpp, fanout_search_budget.cpp, fanout_transit_local.cpp,
// moving_test.cpp, moving_tile_reentry.cpp and source_candidate_inputs.cpp.
bool fpga::auditUnroutedReachability(rtl::Net &net,
                                     const rtl::NetRouteBinding &endpoints,
                                     const Wire &source, const Wire &sink,
                                     std::ostream &out, size_t max_states)
{
    // Diagnostic endpoints are not registered or leased. In particular, do not
    // append a fake binding to the live net just to inspect an unrouted task.
    const std::vector<Wire> route{source, sink};
    return auditRouteReachability(net, std::numeric_limits<size_t>::max(),
                                  endpoints, &route, out, true, max_states);
}

// Hash the exact CB node during source repair.
// Used by the repair frontier, local-exit cache and expansion counters keyed by RepairNode.
// Each hash step mixes the preceding value with the next coordinate or typed-node field.
size_t RouteRepair::RepairNodeHash::operator()(const RepairNode &node) const noexcept
{
    const auto [x, y, kind, id] = node;
    size_t hash = 0;
    for (int value : {x, y, kind, id})
        hash ^= std::hash<int>{}(value) + size_t{0x9e3779b9} + (hash << 6) +
                (hash >> 2);
    return hash;
}

// Visit numeric local arcs and physical jump landings until accepted.
// Called by RouteRepair::RepairSuccessorSearch::collectLocalExits(),
// RouteRepair::RepairSuccessorSearch::visitOrderedSuccessors() and RouteRepair::repairFromSource().
// Physical SRC landings are separate device records visited through a cursor.
//
// Used for ordered source repair, local SRC reachability, and suffix checks.
bool RouteRepair::RepairSuccessorSearch::visitSuccessors(
    const RepairNode &node,
    absl::FunctionRef<bool(const RepairNode &)> visit, bool landings_first) const
{
    const auto [x, y, kind, id] = node;
    auto *tile = device.getTile(x, y);
    if (!tile || !tile->cb_type || id < 0 || id >= CB_MAX_NODES)
        return false;
    auto visit_landings = [&]
    {
        // One SRC can have several physical DST landings on different Tiles.
        Device::JumpTargetCursor landings;
        TileJumpTarget target;
        while (device.nextJumpTarget(*tile, id, landings, target))
            if (visit({target.tile->coord.x, target.tile->coord.y,
                       CB_NODE_DST, target.dst_node}))
                return true;
        return false;
    };
    if (kind == CB_NODE_SRC && landings_first && visit_landings())
        return true;
    if (pnr::FullSearch::visitSuccessors(
            *tile->cb_type, static_cast<CBNodeNameType>(kind), id,
            [&](CBNodeNameType type, int next) { return visit({x, y, type, next}); }))
        return true;
    if (kind == CB_NODE_LOCAL)
        return device.visitLocalTargets(
            *tile, id,
            [&](const TileLocalTarget &target)
            {
                return visit({target.tile->coord.x, target.tile->coord.y,
                              target.node_type, target.node});
            });
    return kind == CB_NODE_SRC && !landings_first && visit_landings();
}

// Check live occupancy and persistent deadends for one source-repair goal.
// Called by RouteRepair::RepairSuccessorSearch::visitOrderedSuccessors().
bool RouteRepair::RepairSuccessorSearch::sourceAvailable(
    Tile &tile, int src) const
{
    if (pnr::TraceRouteForward::isDeadend(tile, src, repairCoord(sink)))
        return false;
    if (!tile.cb.src_busy.jump.testBit(src))
        return true;
    const auto exit = repairNode(tile.coord, CB_NODE_SRC, src);
    if (protected_nodes.contains(exit) || detached.contains(exit))
        return true;
    if (diagnostic)
        *diagnostic << "SOURCE_UNAVAILABLE_GOAL tile=" << tile.coord.x
                    << ',' << tile.coord.y << " src=" << src << '\n';
    return false;
}

// Test whether the next repair expansion belongs inside the full-search window.
// Called by RouteRepair::RepairSuccessorSearch::visitOrderedSuccessors(), RouteRepair::next(), RouteRepair::repairFromSource() and repairFromRetainedFork().
static bool withinRepairFullSearch(Coord from, Coord aim)
{
    return pnr::withinSearchWindow(from, aim, GROUNDING_RADIUS);
}

// Accumulate reachable SRCs through arcs inside one Tile/CB.
// Called by RouteRepair::RepairSuccessorSearch::collectLocalExits() and RouteRepair::RepairSuccessorSearch::localExits().
// A reachable exit can lie several typed arcs away, and each successor has its own connectivity.
void RouteRepair::RepairSuccessorSearch::collectLocalExits(
    const RepairNode &node, Coord origin,
    std::array<NodeMask, CB_NODE_DST + 1> &visited, NodeMask &exits) const
{
    const auto [x, y, kind, id] = node;
    if (Coord{x, y} != origin || id < 0 || id >= CB_MAX_NODES ||
        kind < CB_NODE_LOCAL || kind > CB_NODE_DST || visited[kind].testBit(id))
        return;
    visited[kind].setBit(id);
    if (kind == CB_NODE_SRC)
    {
        exits.setBit(id);
        return;
    }

    visitSuccessors(node,
        [&](const RepairNode &next)
        {
            collectLocalExits(next, origin, visited, exits);
            return false;
        });
}

// Read or build the topology-only SRC mask for a successor in this Tile.
// Called by RouteRepair::RepairSuccessorSearch::visitOrderedSuccessors().
const NodeMask &RouteRepair::RepairSuccessorSearch::localExits(
    const RepairNode &node, Coord origin)
{
    static const NodeMask empty;
    if (repairCoord(node) != origin)
        return empty;
    auto [entry, inserted] = local_exits.try_emplace(node);
    if (inserted)
    {
        if (std::get<2>(node) == CB_NODE_SRC)
            entry->second.setBit(std::get<3>(node));
        else
        {
            std::array<NodeMask, CB_NODE_DST + 1> visited;
            collectLocalExits(node, origin, visited, entry->second);
        }
    }

    return entry->second;
}

// Select the next edge of a free direct jump into the retained suffix's first SRC.
// Used by visitOrderedSuccessors() when a bound source repair approaches its retained Tile.
// Every SRC bit can resolve to different physical Tile/DST pairs, which the local masks cannot identify.
std::optional<RouteRepair::RepairNode> RouteRepair::RepairSuccessorSearch::directRetainedJoin(
    Tile &tile, CBNodeNameType kind, int id, const RepairNode &retained_exit) const
{
    const int retained_src = std::get<3>(retained_exit);
    if (kind == CB_NODE_DST && tile.coord == aim &&
        tile.cb_type->dst_src.get(id).jump.testBit(retained_src))
        return retained_exit;

    NodeMask exits;
    if (kind == CB_NODE_DST)
        exits = tile.cb_type->dst_src.get(id).jump & ~tile.cb.src_busy.jump;
    else if (kind == CB_NODE_SRC)
        exits.setBit(id);
    else
        return std::nullopt;

    for (int src = exits.firstSetBit(); src >= 0; src = exits.nextSetBit(src + 1))
    {
        Device::JumpTargetCursor cursor;
        TileJumpTarget landing;
        while (device.nextJumpTarget(tile, src, cursor, landing))
        {
            if (landing.tile->coord != aim ||
                landing.tile->cb.dst_busy.jump.testBit(landing.dst_node) ||
                !landing.tile->cb_type->dst_src.get(landing.dst_node).jump.testBit(retained_src))
                continue;
            return kind == CB_NODE_SRC ? repairNode(aim, CB_NODE_DST, landing.dst_node)
                                       : repairNode(tile.coord, CB_NODE_SRC, src);
        }

    }

    return std::nullopt;
}

// Stream candidates in terminal, angle, and physical fallback order.
// Called by RouteRepair::repairFromSource().
bool RouteRepair::RepairSuccessorSearch::visitOrderedSuccessors(
    const RepairNode &node, int selected_src, const RepairNode *retained_exit,
    absl::FunctionRef<bool(const RepairNode &, int)> visit)
{
    const auto [x, y, kind, id] = node;
    auto *tile = device.getTile(x, y);
    if (!tile || !tile->cb_type || id < 0 || id >= CB_MAX_NODES)
        return false;

    // A direct edge into the sink takes priority over every angle choice.
    const bool terminal_in_range =
        repairCoord(node) == repairCoord(sink) || kind == CB_NODE_LOCAL ||
        (kind == CB_NODE_SRC && std::get<2>(sink) == CB_NODE_DST);
    const bool has_terminal = terminal_in_range && visitSuccessors(
        node, [&](const RepairNode &next) { return next == sink; });
    if (has_terminal && visit(sink, -1))
        return true;
    const bool nearby = repairing && withinRepairFullSearch({x, y}, aim);
    const auto preferred = nearby && retained_exit
        ? directRetainedJoin(*tile, static_cast<CBNodeNameType>(kind), id, *retained_exit)
        : std::nullopt;
    if (preferred && visit(*preferred, -1))
        return true;

    const bool landings_first = kind == CB_NODE_SRC && !nearby;
    auto visit_remaining = [&](absl::FunctionRef<bool(const RepairNode &)> accept)
    {
        if (!has_terminal && !preferred)
            return visitSuccessors(node, accept, landings_first);
        bool skip_terminal = true;
        return visitSuccessors(node,
            [&](const RepairNode &next)
            {
                if (preferred && next == *preferred)
                    return false;
                if (has_terminal && skip_terminal && next == sink)
                {
                    skip_terminal = false;
                    return false;
                }

                return accept(next);
            }, landings_first);
    };

    // Nearby retained fragments keep the full typed graph order. Otherwise a
    // physical jump landing takes priority over a same-Tile continuation.
    if (nearby || kind == CB_NODE_SRC)
        return visit_remaining([&](const RepairNode &next) { return visit(next, -1); });

    auto toward = [&](int src)
    {
        return visit_remaining(
            [&](const RepairNode &next)
            {
                return localExits(next, tile->coord).testBit(src) &&
                       visit(next, std::get<2>(next) == CB_NODE_SRC ? -1 : src);
            });
    };

    if (selected_src >= 0)
    {
        // The parent controls the SRC order. Also try terminal-only arcs and
        // physical links that lead outside this Tile.
        if (sourceAvailable(*tile, selected_src) && toward(selected_src))
            return true;
        return visit_remaining([&](const RepairNode &next)
            { return localExits(next, tile->coord).firstSetBit() < 0 && visit(next, -1); });
    }

    NodeMask reachable_exits;
    visit_remaining(
        [&](const RepairNode &next)
        {
            reachable_exits |= localExits(next, tile->coord);
            return false;
        });

    auto &cb = *tile->cb_type;
    cb.ensureDerivedMasks();
    pnr::FastSearchCursor source_cursor;
    NodeMask tried_exits;
    for (int src; (src = pnr::fastSearch(cb, aim - tile->coord, source_cursor,
                                        reachable_exits)) >= 0;)
    {
        if (diagnostic && node == source && kind == CB_NODE_LOCAL)
            *diagnostic << "SOURCE_ORDER src=" << src << " deadend="
                        << pnr::TraceRouteForward::isDeadend(
                               *tile, src, repairCoord(sink)) << '\n';
        if (!sourceAvailable(*tile, src))
            continue;
        tried_exits.setBit(src);
        if (toward(src))
            return true;
    }

    // An arc is a fallback exactly when it supported none of the tried SRCs.
    return visit_remaining(
        [&](const RepairNode &next)
        {
            const NodeMask &exits = localExits(next, tile->coord);
            for (int word = 0; word < NodeMask::words_count; ++word)
                if (exits.words[word] & tried_exits.words[word])
                    return false;
            return visit(next, -1);
        });
}

// Record a Repair decision and live Tile snapshots, including when the deadline trace starts mid-search.
// Called by RouteRepair::RetainedSourceTrace, RouteRepair::next(), RouteRepair::repairFromSource(), and RouteRepair::run().
// Each reported endpoint has its own typed node and coordinate.
void RouteRepair::traceRepairDecision(std::string_view phase,
                                      const RepairNode &from,
                                      const RepairNode &to,
                                      std::string_view result)
{
    auto *trace = fpga::RouteSearchTrace::current;
    if (!trace)
        return;
    auto print = [&](const RepairNode &node)
    {
        const auto [x, y, kind, id] = node;
        trace->stream() << '(' << x << ',' << y << ")/" << kind << ':' << id;
    };

    trace->stream() << "REPAIR_DECISION phase=" << phase << " from=";
    print(from);
    trace->stream() << " to=";
    print(to);
    trace->stream() << " result=" << result << '\n';
    for (const auto &node : {from, to})
    {
        auto *tile = fpga::Device::current().getTile(std::get<0>(node),
                                                     std::get<1>(node));
        if (tile)
            trace->snapshot(*tile);
    }

}

// Start timing a repair phase and select the binding for profiling.
// Called by RouteRepair::repairFromSource() and RouteRepair::run().
RouteRepair::RepairPhaseTimer::RepairPhaseTimer(
    const rtl::Net &n, size_t b, const char *p,
    const rtl::NetRouteBinding *unbound, bool observe)
    : enabled(observe && std::getenv("SCALEPNR_PROFILE_REPAIR") != nullptr),
      net(n), binding(b), phase(p),
      gap(std::string_view(p) == "exact_gap_search")
{
    if (!enabled)
        return;
    const auto *bnd = unbound               ? unbound
                      : b < n.routes.size() ? &n.routes[b]
                                            : nullptr;
    // Filter before allocating per-node diagnostics; routing eligibility is
    // unchanged.
    if (const char *filter = std::getenv("SCALEPNR_PROFILE_REPAIR_NET");
        filter && *filter && n.name.find(filter) == std::string::npos &&
        (!bnd || bnd->route_name.find(filter) == std::string::npos))
    {
        enabled = false;
        return;
    }

    began = start = std::chrono::steady_clock::now();
    parent = current;
    if (parent)
        parent->pause(start);
    current = this;
    id = ++sequence;
    revision = routeMutationRevision();
    if (bnd)
    {
        route_id = bnd->route_id;
        route_name = bnd->route_name;
    }

    add(gap ? RepairCounter::gap_calls : RepairCounter::source_calls);
}

// Add a count to the selected repair statistic when profiling is active.
// Called by RouteRepair::RepairPhaseTimer::RepairPhaseTimer(), RouteRepair::RepairPhaseTimer::expand(),
// RouteRepair::RepairPhaseTimer::~RepairPhaseTimer(), RouteRepair::collectSharedRepairEdges(),
// RouteRepair::next(), RouteRepair::repairFromSource() and RouteRepair::run().
void RouteRepair::RepairPhaseTimer::add(RepairCounter counter, uint64_t amount)
{
    if (enabled)
        stats.counters[unsigned(counter)] += amount;
}

// Record a search expansion and track which repair nodes were expanded.
// Called by RouteRepair::next(), RouteRepair::repairFromSource() and RouteRepair::traceNearbyGapBackward().
void RouteRepair::RepairPhaseTimer::expand(const RepairNode &node)
{
    if (!enabled)
        return;
    add(gap ? RepairCounter::gap_expanded : RepairCounter::source_expanded);
    auto &bits = expanded_nodes[node];
    const uint8_t own = gap ? 1 : 2;
    const bool fresh = !(bits & own);
    add(gap ? (fresh ? RepairCounter::gap_unique
                     : RepairCounter::gap_reexpanded)
            : (fresh ? RepairCounter::source_unique
                     : RepairCounter::source_reexpanded));
    if (gap && fresh && (bits & 2))
        add(RepairCounter::gap_source_overlap);
    bits |= own;
    if (!gap && fresh && parent && parent->gap)
    {
        auto &shared = parent->expanded_nodes[node];
        if (shared & 2)
            parent->add(RepairCounter::source_cross_call_repeat);
        else if (shared & 1)
            parent->add(RepairCounter::gap_source_overlap);
        shared |= 2;
    }

}

// Accumulate elapsed time for the active repair phase.
// Called by RouteRepair::RepairPhaseTimer::RepairPhaseTimer(), RouteRepair::RepairPhaseTimer::next() and RouteRepair::RepairPhaseTimer::~RepairPhaseTimer().
void RouteRepair::RepairPhaseTimer::pause(std::chrono::steady_clock::time_point now)
{
    const auto found =
        std::find(repairPhaseNames.begin(), repairPhaseNames.end(), phase);
    if (found != repairPhaseNames.end())
        stats.seconds[found - repairPhaseNames.begin()] +=
            std::chrono::duration<double>(now - start).count();
}

// End the previous profiling interval and start the named repair phase.
// Called by RouteRepair::repairFromSource() and RouteRepair::run().
void RouteRepair::RepairPhaseTimer::next(const char *p)
{
    if (enabled)
    {
        const auto now = std::chrono::steady_clock::now();
        pause(now);
        start = now;
    }

    phase = p;
}

// Finish phase accounting and record the final repair outcome.
// Called on scope exit in RouteRepair::repairFromSource() and RouteRepair::run().
// Per-phase and per-counter differences must be accumulated under their respective indices.
RouteRepair::RepairPhaseTimer::~RepairPhaseTimer()
{
    if (!enabled)
        return;
    const auto end = std::chrono::steady_clock::now();
    pause(end);
    if (cancelled)
        add(RepairCounter::cancelled);
    if (success)
        add(gap ? RepairCounter::gap_success
                : RepairCounter::source_success);
    for (size_t i = 0; i < stats.counters.size(); ++i)
        RouteRepair::statistics.counters[i] += stats.counters[i];
    for (size_t i = 0; i < stats.seconds.size(); ++i)
        RouteRepair::statistics.seconds[i] += stats.seconds[i];
    std::ostringstream out;
    out << "REPAIR_CALL id=" << id
        << " parent=" << (parent ? parent->id : 0)
        << " kind=" << (gap ? "gap" : "source")
        << " net=" << std::quoted(net.name)
        << " route=" << std::quoted(route_name) << " binding=" << binding
        << " route_id=" << route_id << " revision=" << revision
        << " end_revision=" << routeMutationRevision() << " result="
        << (success     ? "success"
            : cancelled ? "cancelled"
                        : "failed")
        << " wall_s=" << std::chrono::duration<double>(end - began).count();
    for (size_t i = 0; i < stats.counters.size(); ++i)
        if (stats.counters[i])
            out << ' ' << repairCounterNames[i] << '=' << stats.counters[i];
    for (size_t i = 0; i < stats.seconds.size(); ++i)
        if (stats.seconds[i])
            out << ' ' << repairPhaseNames[i] << "_s=" << stats.seconds[i];
    out << '\n';
    const auto line = out.str();
    std::fwrite(line.data(), 1, line.size(), stderr);
    current = parent;
    if (parent)
        parent->start = std::chrono::steady_clock::now();
}

thread_local RouteRepair::RepairPhaseTimer *RouteRepair::RepairPhaseTimer::current = nullptr;
thread_local uint64_t RouteRepair::RepairPhaseTimer::sequence = 0;

// Build a typed repair-node key from Tile coordinates and a node number.
// Called by RouteRepair::RepairSuccessorSearch::sourceAvailable(), RouteRepair::next(),
// RouteRepair::repairFromSource(), RouteRepair::run() and RouteRepair::traceNearbyGapBackward().
RouteRepair::RepairNode RouteRepair::repairNode(Coord at, int type, int node)
{
    return {at.x, at.y, type, node};
}

// Extract the Tile coordinates from a repair-node key.
// Called by RouteRepair::RepairSuccessorSearch::localExits(),
// RouteRepair::RepairSuccessorSearch::sourceAvailable(),
// RouteRepair::RepairSuccessorSearch::visitOrderedSuccessors() and RouteRepair::repairFromSource().
Coord RouteRepair::repairCoord(const RepairNode &node)
{
    return {std::get<0>(node), std::get<1>(node)};
}

// Numeric expansion needs one lease bit, not a copy of the 4096-bit mask.
// Called by RouteRepair::repairFromSource() and RouteRepair::run().
bool RouteRepair::repairNodeLeased(const CBState &state, int kind, int id)
{
    switch (kind)
    {
    case CB_NODE_SRC:
        return state.src_busy.jump.testBit(id);
    case CB_NODE_DST:
        return state.dst_busy.jump.testBit(id);
    case CB_NODE_JOINT:
        return state.joint_busy.jump.testBit(id);
    case CB_NODE_LOCAL:
        return state.local_busy.local.testBit(id);
    default:
        return false;
    }

}

// Select the mutable lease mask corresponding to a typed repair node.
// Called by RouteRepair::RepairNodeLease::RepairNodeLease().
NodeMask &RouteRepair::RepairNodeLease::nodeMask(CBState &state, int kind)
{
    switch (kind)
    {
    case CB_NODE_SRC:
        return state.src_busy.jump;
    case CB_NODE_DST:
        return state.dst_busy.jump;
    case CB_NODE_JOINT:
        return state.joint_busy.jump;
    case CB_NODE_LOCAL:
        return state.local_busy.local;
    default:
        throw std::logic_error("invalid source trace node type");
    }

}

// Reserve a typed repair node for the current search branch.
// Called by RouteRepair::repairFromSource().
RouteRepair::RepairNodeLease::RepairNodeLease(
    Tile &tile, const RepairNode &at, std::set<RepairNode> &protected_nodes,
    std::set<RepairNode> &detached)
    : mask(nodeMask(tile.cb, std::get<2>(at))), node(std::get<3>(at)),
      was_leased(mask.testBit(node)), reusable_nodes(&protected_nodes),
      reusable_node(protected_nodes.extract(at))
{
    if (reusable_node.empty())
    {
        reusable_nodes = &detached;
        reusable_node = detached.extract(at);
    }

    mask.setBit(node);
}

// Restore the node's prior lease and return its detached reuse entry.
// Called on scope exit in RouteRepair::repairFromSource().
RouteRepair::RepairNodeLease::~RepairNodeLease()
{
    if (!was_leased)
        mask.clearBit(node);
    if (!reusable_node.empty())
        reusable_nodes->insert(std::move(reusable_node));
}

// Visit the live bindings passing through a Tile, including branches that borrow their incoming DST.
// Called by RouteRepair::collectSharedRepairEdges(), RouteRepair::traceNearbyGapBackward() and canDriveRetainedIsland().
// Registrations identify individual bindings and older Tiles list the nets whose bindings must be checked.
static void visitRepairTileBindings(Tile &tile, absl::FunctionRef<void(rtl::Net &, size_t)> inspect)
{
    if (tile.routed_bindings_authoritative)
    {
        for (const auto &ref : tile.routed_bindings)
            if (ref.net)
                inspect(*ref.net, ref.net->findRouteBindingById(ref.route_id));
    }

    else
    {
        for (const auto &ref : tile.routedNets)
            if (ref.peer)
                for (size_t i = 0; i < ref.peer->routes.size(); ++i)
                    inspect(*ref.peer, i);
    }
}

// Find the exact departures already carried by the physical source at this DST.
// Called by RouteRepair::next().
void RouteRepair::collectSharedRepairEdges(
    Tile &tile, int dst, const rtl::NetRouteBinding &source,
    NodeMask &found, SharedRepairEdges &edges)
{
    found = {};
    auto *observations = RepairPhaseTimer::current;
    auto inspect = [&](rtl::Net &net, size_t index)
    {
        if (observations)
            observations->add(RepairCounter::shared_binding_visits);
        if (index >= net.routes.size())
            return;
        auto &b = net.routes[index];
        if (observations)
            observations->add(RepairCounter::shared_source_checks);
        if (!rtl::sameRouteSource(b.from, b.from_port, source.from,
                                  source.from_port))
            return;
        const auto *route = routeBindingStorage(b);
        if (!route)
            return;
        for (size_t i = 0; i < route->size(); ++i)
        {
            const auto &w = (*route)[i];
            if (observations)
                observations->add(RepairCounter::shared_fragment_checks);
            int src = -1;
            SharedRepairEdge edge;
            if (w.type == Wire::WIRE_CROSSBAR)
            {
                if (w.pos == 0 || w.local != dst ||
                    !sameCoord(w.from, tile.coord))
                    continue;
                src = w.jump;
                edge = {w.to, w.dst, w.joint, w.joint2};
            }

            else if (w.type == Wire::WIRE_ROUTE_EDGE &&
                     w.from_node_type == CB_NODE_DST && w.from_node == dst &&
                     sameCoord(w.from, tile.coord))
            {
                // Decode the same local arc and jump from contiguous typed
                // fragments. Never infer a shared exit from SRC ownership alone
                // or cross a gap.
                int kind = CB_NODE_DST, node = dst, joints = 0;
                for (size_t j = i; j < route->size() && j < i + 4; ++j)
                {
                    const auto &part = (*route)[j];
                    if (j != i && observations)
                        observations->add(
                            RepairCounter::shared_fragment_checks);
                    if (part.type != Wire::WIRE_ROUTE_EDGE ||
                        !sameCoord(part.from, tile.coord) ||
                        part.from_node_type != kind || part.from_node != node ||
                        part.to_node < 0 || part.to_node >= CB_MAX_NODES)
                        break;
                    if (kind == CB_NODE_SRC)
                    {
                        if (part.to_node_type == CB_NODE_DST)
                        {
                            src = node;
                            edge.to = part.to;
                            edge.dst = part.to_node;
                        }

                        break;
                    }

                    if (!sameCoord(part.to, tile.coord))
                        break;
                    if (part.to_node_type == CB_NODE_JOINT && joints < 2)
                    {
                        edge.joint2 = edge.joint;
                        edge.joint = part.to_node;
                        ++joints;
                    }

                    else if (part.to_node_type != CB_NODE_SRC)
                        break;
                    kind = part.to_node_type;
                    node = part.to_node;
                }

            }

            if (src < 0 || src >= CB_MAX_NODES || edge.dst < 0 ||
                !routeUsesNode(*route, tile, CB_NODE_SRC, src, false, true))
                continue;
            found.setBit(src);
            edges[src] = edge;
        }

    };

    visitRepairTileBindings(tile, inspect);
}

// The configured cap bounds fast free probes, not a later explicit-budget retry.
// Called by RouteRepair::repairFromSource() and routeUnboundWithPolicies().
static size_t sourceFreeStateLimit(size_t max_states)
{
    if (const char *value = std::getenv("SCALEPNR_FREE_SEARCH_STATES"))
    {
        const std::string_view setting(value);
        size_t requested = 0;
        const auto parsed = std::from_chars(
            setting.data(), setting.data() + setting.size(), requested);
        if (parsed.ec != std::errc{} ||
            parsed.ptr != setting.data() + setting.size() || !requested)
            throw std::runtime_error(
                "SCALEPNR_FREE_SEARCH_STATES must be a positive integer");
        return std::min(max_states, requested);
    }

    return max_states;
}

// Check whether one physical Tile crossing could finish a repair at its sink.
// Used by repairFromSource() on a landing with just one crossing left.
// SRC and dedicated LOCAL mappings have independent physical landings, resolved by Device.
static bool hasLastRepairHop(const Tile &from, const Tile &sink)
{
    if (!from.cb_type)
        return false;

    auto &device = Device::current();
    for (const auto &[src, entries] : from.cb_type->dst_by_src.values)
    {
        Device::JumpTargetCursor cursor;
        TileJumpTarget target;
        while (device.nextJumpTarget(from, src, cursor, target))
            if (target.tile == &sink)
                return true;
    }

    for (const auto &[local, entries] : from.cb_type->local_by_local.values)
        if (device.visitLocalTargets(from, local,
                [&](const TileLocalTarget &target) { return target.tile == &sink; }))
            return true;

    return false;
}
// Connect a retained or transit SRC to the mapped driver through angle-ranked predecessors.
// Called by fromLanding() for each physical predecessor and by connect() for a retained SRC.
bool RouteRepair::RetainedSourceTrace::next(Tile &tile, int src, int hops_left,
                                           bool takeoff_only, std::vector<RepairNode> &path,
                                           int retained_dst)
{
    if (!remaining || (cancel && cancel()) || !pnr::InputRepairBudget::expand())
        return false;
    --remaining;
    timer.add(RepairCounter::source_labels);
    pnr::countRouteSearchExpansion(pnr::RouteSearchEngine::repair_fast);
    const auto exit = repairNode(tile.coord, CB_NODE_SRC, src);
    timer.expand(exit);
    traceRepairDecision("source_reverse", exit, source, "expand_src");
    const Coord driver = repairCoord(source);
    if (tile.coord == driver && pnr::localSearch(*tile.cb_type, pnr::LocalSearchDirection::output,
        std::get<3>(source), src, tile.cb.joint_busy.jump, [&](pnr::LocalPath takeoff)
        {
            auto previous = source;
            for (int joint : {takeoff.joint2, takeoff.joint})
            {
                if (joint < 0)
                    continue;
                const auto node = repairNode(driver, CB_NODE_JOINT, joint);
                if (!allowed(previous, node))
                    return false;
                previous = node;
            }

            if (!allowed(previous, exit))
                return false;
            path.push_back(source);
            for (int joint : {takeoff.joint2, takeoff.joint})
                if (joint >= 0)
                    path.push_back(repairNode(driver, CB_NODE_JOINT, joint));
            path.push_back(exit);
            return true;
        }))
    {
        traceRepairDecision("source_reverse", source, exit, "takeoff");
        return true;
    }

    if (!hops_left || takeoff_only)
    {
        traceRepairDecision("source_reverse", exit, source,
                            takeoff_only ? "takeoff_only" : "hop_limit");
        return false;
    }

    using Backward = pnr::TraceRouteBackward;
    const auto *masks = Backward::reverseMasks(index, *tile.cb_type);
    if (!masks)
        return false;
    const auto angle = driver - tile.coord;
    const auto *directions = Backward::backwardDirections(index, tile);
    const NodeMask locals = masks->source_locals.get(src).local &
                            ~(tile.cb.local_busy.local | tile.pin_state.leased_nodes);
    const NodeMask joints = masks->source_joints.get(src).joint & ~tile.cb.joint_busy.jump;
    const NodeMask *entries = &masks->source_dsts.get(src).jump;
    NodeMask occupied = tile.cb.dst_busy.jump;
    if (retained_dst >= 0)
        occupied.clearBit(retained_dst);
    // A reachable driver SRC with a valid Takeoff completes this trace.
    // Try that direct connection before following transit through the driver Tile.
    if (tile.coord != driver && withinRepairFullSearch(tile.coord, driver) &&
        (*entries & ~occupied).for_each_set_bit([&](int dst)
        {
            return allowed(repairNode(tile.coord, CB_NODE_DST, dst), exit) &&
                   fromLanding(tile, dst, hops_left, path, true);
        }))
    {
        path.push_back(exit);
        return true;
    }

    pnr::CrossbarBridgeCursor bridges;
    pnr::CrossbarBridge bridge;
    while (remaining && !pnr::InputRepairBudget::stopped() && !(cancel && cancel()))
    {
        const auto via = bridge.node < 0 ? exit : repairNode(tile.coord, bridge.type, bridge.node);
        pnr::BackwardDstCursor cursor;
        for (int dst; remaining && (dst = pnr::fastSearch(directions, angle, cursor,
                                                          *entries, occupied)) >= 0;)
        {
            const auto arrival = repairNode(tile.coord, CB_NODE_DST, dst);
            if (!allowed(arrival, via) || (via != exit && !allowed(via, exit)))
                continue;
            traceRepairDecision("source_reverse", arrival, exit, "try_transit");
            Backward::HopLeases leases;
            leases.lease(tile.cb.src_busy.jump, src);
            if (bridge.node >= 0)
                leases.lease(bridge.type == CB_NODE_LOCAL ? tile.cb.local_busy.local
                                                          : tile.cb.joint_busy.jump, bridge.node);
            if (fromLanding(tile, dst, hops_left, path))
            {
                if (via != exit)
                    path.push_back(via);
                path.push_back(exit);
                return true;
            }

        }

        bridge = pnr::fastSearch(bridges, locals, joints);
        if (bridge.node < 0)
            break;
        entries = bridge.type == CB_NODE_LOCAL ? &masks->local_dsts.get(bridge.node).jump
                                               : &masks->joint_dsts.get(bridge.node).jump;
    }

    return false;
}
// Follow an angle-ranked physical predecessor or complete the exact driver Takeoff from a DST.
// Called by next() between SRCs and by connect() for a detached Grounding.
bool RouteRepair::RetainedSourceTrace::fromLanding(Tile &tile, int dst, int hops_left,
                                                  std::vector<RepairNode> &path,
                                                  bool driver_only)
{
    if (hops_left <= 0)
        return false;
    using Backward = pnr::TraceRouteBackward;
    const auto arrival = repairNode(tile.coord, CB_NODE_DST, dst);
    const Coord driver = repairCoord(source);
    const auto angle = driver - tile.coord;
    const bool marked = tile.cb.dst_deadend.jump.testBit(dst);
    const bool occupied = tile.cb.dst_busy.jump.testBit(dst);
    auto incoming = Backward::incomingCursor(index, {tile.coord.x, tile.coord.y, dst});
    while (remaining && !pnr::InputRepairBudget::stopped() && !(cancel && cancel()))
    {
        const auto *pred = pnr::fastSearch(incoming, angle);
        if (!pred)
            break;
        if (!pred->tile || !pred->tile->cb_type)
            continue;
        const auto departure = repairNode(pred->tile->coord, CB_NODE_SRC, pred->src);
        if (pred->tile->cb.src_busy.jump.testBit(pred->src))
        {
            traceRepairDecision("source_reverse", departure, arrival, "src_busy");
            continue;
        }
        if ((marked || driver_only) && pred->tile->coord != driver)
        {
            traceRepairDecision("source_reverse", departure, arrival,
                                marked ? "dst_deadend" : "driver_only");
            continue;
        }
        if (driver_only && !pnr::localSearch(*pred->tile->cb_type,
                pnr::LocalSearchDirection::output, std::get<3>(source), pred->src,
                pred->tile->cb.joint_busy.jump))
        {
            traceRepairDecision("source_reverse", departure, arrival, "no_driver_takeoff");
            continue;
        }
        if (occupied && !allowed(departure, arrival))
            continue;

        traceRepairDecision("source_reverse", departure, arrival, "try_predecessor");
        Backward::HopLeases leases;
        leases.lease(tile.cb.dst_busy.jump, dst);
        const pnr::RouteTileVisit entrance{pred->tile == &tile ? nullptr : pred->tile};
        if (!entrance.accepted)
            continue;
        if (next(*pred->tile, pred->src, hops_left - 1, marked || driver_only, path))
        {
            path.push_back(arrival);
            return true;
        }

    }

    return false;
}
// Reconnect the private retained SRC or Grounding DST and append the verified suffix.
// Called by repairFromSource() when an exact GAP cannot be closed and the predecessor index is available.
// Each suffix arc carries its own live ownership and crossing cost.
bool RouteRepair::RetainedSourceTrace::connect(std::span<const RepairNode> suffix,
                                              const std::set<RepairNode> &detached,
                                              int max_hops, std::vector<RepairNode> &path)
{
    const auto first_src = std::find_if(suffix.begin(), suffix.end(), [](const RepairNode &node)
        { return std::get<2>(node) == CB_NODE_SRC; });
    const bool retained_grounding = first_src == suffix.end();
    const auto seed = retained_grounding ? suffix.begin() : first_src;
    if (repairCoord(*seed) != repairCoord(suffix.front()) || !detached.contains(*seed) ||
        (retained_grounding && (std::get<2>(*seed) != CB_NODE_DST ||
                                repairCoord(*seed) != repairCoord(suffix.back()))))
        return false;

    for (auto node = seed + 1; node != suffix.end(); ++node)
    {
        if ((cancel && cancel()) || *node == source || !allowed(node[-1], *node))
            return false;
        max_hops -= repairCoord(node[-1]) != repairCoord(*node);
    }

    const Coord at = repairCoord(*seed);
    auto *tile = Device::current().getTile(at.x, at.y);
    if (max_hops < 0 || !tile || !tile->cb_type)
        return false;
    const pnr::RouteTileVisit entrance{tile};
    if (!entrance.accepted)
        return false;
    pnr::Docking::prepareBackwardTrace(index);
    // The original DST still belongs to the detached suffix. The old
    // departure was cut, so Repair may connect a new predecessor to that DST.
    const auto &entry = suffix.front();
    const int retained_dst = first_src == suffix.begin() + 1 &&
                             std::get<2>(entry) == CB_NODE_DST && detached.contains(entry)
                                 ? std::get<3>(entry) : -1;
    traceRepairDecision("source_reverse", *seed, source,
                        retained_grounding ? "retained_grounding" : "retained_src");
    const bool connected = retained_grounding
        ? fromLanding(*tile, std::get<3>(*seed), max_hops, path)
        : next(*tile, std::get<3>(*seed), max_hops, false, path, retained_dst);
    if (!connected)
        return false;
    path.insert(path.end(), seed + 1, suffix.end());
    return true;
}
// Reconnect the mapped driver to a retained suffix or directly to the input.
// Called by RouteRepair::run(), RouteDesign::repairTaskGapsImpl(), and the source completion and diagnostic helpers.
bool RouteRepair::repairFromSource(
    rtl::Net &net, size_t index, const std::function<bool()> &cancel,
    size_t max_states, int max_hops,
    const fpga::RepairGroundingPreemption &grounding_preemption,
    const rtl::NetRouteBinding *unbound,
    const std::vector<Wire> *endpoints,
    bool existing_takeoff_only, bool diagnostic_only,
    int cost_scale, std::ostream *diagnostic_log,
    bool diagnostic_frontier, bool fast_free_probe,
    const RepairIncomingSources &incoming_sources,
    bool *budget_limited,
    bool preview_relocated_source, const RepairTakeoff *takeoff,
    pnr::BackwardResolveIndex *reverse_index)
{
    using SourceLabelMap = absl::flat_hash_map<std::pair<RepairNode, int>, int>;
    const pnr::RouteTileVisit::Attempt route_attempt{&net};
    RepairPhaseTimer timer(net, index, "source_setup", unbound,
                           !diagnostic_only);
    const std::function<bool()> cancelled =
        cancel ? std::function<bool()>(
                     [&]
                     {
                         const bool stop = cancel();
                         timer.cancelled |= stop;
                         return stop;
                     })

               : std::function<bool()>{};
    const auto &binding = unbound ? *unbound : net.routes[index];
    const auto *route =
        endpoints ? endpoints : routeBindingStorage(net.routes[index]);
    if (!route || route->size() < 2 || !max_states || max_hops < 0 ||
        route->front().type != Wire::WIRE_TILE_PIN ||
        route->back().type != Wire::WIRE_TILE_PIN || (cancelled && cancelled()))
        return false;
    // Limit only free-source labels; terminal preemption keeps its own budget.
    // Failure diagnostics retain the caller's limit to distinguish budget
    // exhaustion.
    size_t free_states = takeoff ? takeoff->remaining_states
                               : !diagnostic_only && fast_free_probe
                                   ? sourceFreeStateLimit(max_states)
                                   : max_states;
    auto &device = Device::current();
    const auto source =
        repairNode(route->front().from, CB_NODE_LOCAL, route->front().local);
    const auto sink =
        repairNode(route->back().from, CB_NODE_LOCAL, route->back().local);
    const char *audit_filter =
        std::getenv("SCALEPNR_AUDIT_SOURCE_REACHABILITY");
    const bool trace =
        diagnostic_log || (audit_filter && *audit_filter &&
                           net.name.find(audit_filter) != std::string::npos);
    const bool trace_frontier =
        trace && (!diagnostic_only || diagnostic_frontier);
    const bool debug_repair =
        std::getenv("SCALEPNR_DEBUG_ROUTE_REPAIR") != nullptr;
    std::ofstream search_file;
    std::ostream &search_log = diagnostic_log ? *diagnostic_log : search_file;
    if (trace)
    {
        if (!diagnostic_log)
        {
            const char *path = std::getenv("SCALEPNR_SOURCE_REACHABILITY_LOG");
            search_file.open(path && *path ? path : "source_reachability.log",
                             std::ios::app);
        }

        search_log << "SOURCE_SEARCH begin net=" << net.name
                   << " binding=" << index
                   << " diagnostic_only=" << diagnostic_only
                   << " max_states=" << max_states
                   << " free_states=" << free_states
                   << " cost_scale=" << cost_scale << '\n';
    }

    auto same_source = [&](const rtl::NetRouteBinding &other)
    {
        return rtl::sameRouteSource(other.from, other.from_port, binding.from,
                                    binding.from_port);
    };

    // Source-tile registrations contain the source tree, including aliases.
    // No device-wide scan or persistent search cache is needed.
    std::unordered_set<rtl::Net *> nets{&net};
    auto *source_tile =
        device.getTile(std::get<0>(source), std::get<1>(source));
    if (!source_tile)
        return false;
    for (auto &ref : source_tile->routedNets)
        if (ref.peer)
            nets.insert(ref.peer);
    std::map<RepairNode, std::set<RepairNode>> inputs;
    // An interrupted physical input can have several RTL consumers. Replace
    // those bindings together if a new path changes an incoming arc in their
    // disconnected tails. Never repoint a resource used by a live prefix, a
    // completed route, or a different destination's retained tail.
    std::vector<NetRouteRef> terminal_group;
    std::set<RepairNode> detached, protected_nodes;
    for (auto *n : nets)
        for (size_t bi = 0; bi < n->routes.size(); ++bi)
        {
            auto &b = n->routes[bi];
            if (!same_source(b))
                continue;
            const auto *old = routeBindingStorage(b);
            if (!old)
                continue;
            size_t last_gap = old->size();
            for (size_t i = 0; i < old->size(); ++i)
                if ((*old)[i].type == Wire::WIRE_GAP)
                    last_gap = i;
            const bool replaceable =
                !unbound && last_gap < old->size() && old->size() >= 2 &&
                old->front().type == Wire::WIRE_TILE_PIN &&
                old->back().type == Wire::WIRE_TILE_PIN &&
                repairNode(old->front().from, CB_NODE_LOCAL,
                           old->front().local) == source &&
                repairNode(old->back().from, CB_NODE_LOCAL,
                           old->back().local) == sink;
            if (replaceable)
                terminal_group.push_back({n, bi});
            for (size_t i = 0; i < old->size(); ++i)
            {
                const auto &w = (*old)[i];
                auto mark = [&](const RepairNode &node)
                {
                    (replaceable && i > last_gap ? detached : protected_nodes)
                        .insert(node);
                };

                if (w.type == Wire::WIRE_ROUTE_EDGE)
                {
                    const auto from =
                        repairNode(w.from, w.from_node_type, w.from_node);
                    const auto to = repairNode(w.to, w.to_node_type, w.to_node);
                    inputs[to].insert(from);
                    mark(from);
                    mark(to);
                }

                else if (w.type == Wire::WIRE_CROSSBAR)
                {
                    auto previous = repairNode(
                        w.from, w.pos == 0 ? CB_NODE_LOCAL : CB_NODE_DST,
                        w.local);
                    mark(previous);
                    auto add = [&](RepairNode next)
                    {
                        inputs[next].insert(previous);
                        mark(next);
                        previous = next;
                    };

                    if (w.joint2 >= 0)
                        add(repairNode(w.from, CB_NODE_JOINT, w.joint2));
                    if (w.joint >= 0)
                        add(repairNode(w.from, CB_NODE_JOINT, w.joint));
                    if (w.jump >= 0)
                    {
                        add(repairNode(w.from, CB_NODE_SRC, w.jump));
                        add(repairNode(w.to, CB_NODE_DST, w.dst));
                    }

                    else if (i + 1 < old->size() &&
                             (*old)[i + 1].type == Wire::WIRE_TILE_PIN)
                    {
                        add(repairNode((*old)[i + 1].from, CB_NODE_LOCAL,
                                       (*old)[i + 1].local));
                    }

                }

                else if (w.type == Wire::WIRE_TILE_PIN)
                {
                    mark(repairNode(w.from, CB_NODE_LOCAL, w.local));
                }

            }

        }

    for (const auto &node : protected_nodes)
        detached.erase(node);
    size_t terminal_leaf_rejections = 0;
    // A terminal pin may be hidden behind a short JOINT/LOCAL chain. Prove
    // these dead branches locally instead of spending frontier slots on each
    // intermediary. An unresolved/deeper branch stays eligible; this is not
    // a congestion heuristic and never rejects a potentially useful exit.
    auto terminal_branch = [&](const RepairNode &start)
    {
        std::array<RepairNode, 8> visiting;
        auto continues = [&](auto &&self, const RepairNode &node,
                             size_t depth) -> bool
        {
            if (node == source || node == sink)
                return true;
            for (size_t i = 0; i < depth; ++i)
                if (visiting[i] == node)
                    return false;
            if (depth == visiting.size())
                return true;
            const auto [x, y, kind, id] = node;
            auto *at = device.getTile(x, y);
            if (!at || !at->cb_type || id < 0 || id >= CB_MAX_NODES)
                return false;
            if (kind != CB_NODE_LOCAL && kind != CB_NODE_JOINT)
                return true;
            visiting[depth] = node;
            const auto &cb = *at->cb_type;
            auto follow = [&](const NodeMask &bits, int next_kind)
            {
                return bits.for_each_set_bit(
                    [&](int next)
                    {
                        return self(self, RepairNode{x, y, next_kind, next},
                                    depth + 1);
                    });
            };

            if (kind == CB_NODE_JOINT)
            {
                return cb.joint_src[id].jump.firstSetBit() >= 0 ||
                       follow(cb.joint_joint[id].joint, CB_NODE_JOINT) ||
                       follow(cb.joint_local[id].local, CB_NODE_LOCAL);
            }

            if (cb.local_src[id].jump.firstSetBit() >= 0 ||
                follow(cb.local_joint[id].joint, CB_NODE_JOINT) ||
                follow(cb.local_local[id].local, CB_NODE_LOCAL))
                return true;
            return device.visitLocalTargets(
                *at, id, [&](const TileLocalTarget &target)
                {
                    return self(self,
                                repairNode(target.tile->coord, target.node_type,
                                           target.node),
                                depth + 1);
                });
        };

        return !continues(continues, start, 0);
    };

    RouteOwnerQueries owner_queries;
    const auto local_restriction = [&](Tile &tile, const RepairNode &node,
                                       bool busy, bool preview_cut) -> std::string_view
    {
        const auto kind = std::get<2>(node);
        const auto id = std::get<3>(node);
        if (busy && !preview_cut && !protected_nodes.contains(node) && !detached.contains(node))
            return "unavailable_lease";
        if ((kind == CB_NODE_LOCAL || kind == CB_NODE_JOINT) && node != sink &&
            node != source && terminal_branch(node))
            return "terminal_leaf";
        if (kind == CB_NODE_JOINT || (kind == CB_NODE_LOCAL && node != sink && node != source))
        {
            // A packed input can reserve a LOCAL or JOINT at any Tile on the path.
            const bool terminal_tile = tile.coord == repairCoord(sink);
            const auto reserved = packedInputJointReservations(
                tile, terminal_tile ? binding.to : nullptr,
                terminal_tile ? binding.to_port : std::string{});
            if (kind == CB_NODE_JOINT ? reserved.testBit(id) : tile.input_local_reservations.count(id))
                return "packed_reservation";
        }
        return {};
    };
    // Filter unavailable local resources before expensive ownership checks.
    // Called by allowed() and the first Takeoff allocation in repairFromSource().

    // Validate connectivity usage and ownership, including completed paths.
    // Deadends restrict search expansion, not acceptance of an existing path.
    auto allowed = [&](const RepairNode &from, const RepairNode &to,
                       std::span<const fpga::RouteCutNode> released = {})
    {
        auto decision = [&](bool ok, std::string_view reason)
        {
            if (auto *trace = RouteSearchTrace::current)
                trace->stream() << "ELIGIBILITY accepted=" << ok << '\n';
            traceRepairDecision("source_eligibility", from, to, reason);
            return ok;
        };

        auto [x, y, kind, id] = to;
        auto *tile = device.getTile(x, y);
        if (!tile || !tile->cb_type || id < 0 || id >= CB_MAX_NODES)
            return decision(false, "invalid_node");
        bool busy = repairNodeLeased(tile->cb, kind, id);
        if (kind == CB_NODE_LOCAL)
            busy |= tile->isPinNodeLeased(id);
        if (const auto restriction = local_restriction(*tile, to, busy, !released.empty());
            !restriction.empty())
        {
            terminal_leaf_rejections += restriction == "terminal_leaf";
            return decision(false, restriction);
        }

        if (busy)
        {
            auto provisionally_released = [&]
            {
                return std::any_of(
                    released.begin(), released.end(),
                    [&](const auto &cut)
                    {
                        return sameCoord(cut.tile, tile->coord) &&
                               cut.type == kind && cut.node == id;
                    });
            };

            // These two sets already describe every node in the same-source
            // fragments above. An absent busy node cannot be a reusable source
            // resource. Do not scan unrelated owners just to rediscover that
            // fact. Explicit provisional cuts still go through full preemption
            // validation.
            if (!protected_nodes.contains(to) && !detached.contains(to))
                return decision(provisionally_released(),
                                "provisional_cut_check");
            const bool terminal_input =
                to == sink ||
                (kind == CB_NODE_JOINT &&
                 sameCoord(tile->coord,
                           Coord{std::get<0>(sink), std::get<1>(sink)}));
            bool private_terminal = terminal_input;
            if (debug_repair)
                std::fprintf(stderr,
                             "REPAIR verify_source_owner=(%d,%d)/%d:%d\n", x, y,
                             kind, id);
            timer.add(RepairCounter::owner_checks);
            if (!owner_queries.allMatch(
                    *tile, static_cast<CBNodeNameType>(kind), id,
                    [&](const auto &o)
                    {
                        if (!same_source(o.net->routes[o.binding_index]))
                            return false;
                        private_terminal &=
                            o.net == &net && o.binding_index == index;
                        return true;
                    }))

                return decision(provisionally_released(),
                                "owner_mismatch_cut_check");
            const auto old = inputs.find(to);
            if (!preview_relocated_source && old != inputs.end() &&
                (old->second.size() != 1 || !old->second.count(from)))
            {
                // The detached suffix may be rejoined at a SRC as well as at
                // its terminal JOINT/LOCAL. This is provisional: all affected
                // consumers are replaced only after a complete source-to-input
                // path is valid.
                if (!detached.contains(to) &&
                    (unbound || !private_terminal ||
                     !repairBoundaryIsUnshared(
                         net, index, *tile, static_cast<CBNodeNameType>(kind),
                         id)))
                    return decision(false, "different_incoming_arc");
            }

        }

        return decision(true, "eligible");
    };

    auto *sink_tile = device.getTile(std::get<0>(sink), std::get<1>(sink));
    if (!sink_tile || !sink_tile->cb_type)
        return false;
    // Destination Moving has not invalidated the moved source tree yet. Its
    // owned resources will be released at commit, including the old sink pin.
    // The preview may reuse/repoint those nodes, but still checks every live
    // owner in allowed(); unrelated routes and candidate input leases stay
    // busy.
    if (unbound &&
        !(preview_relocated_source && protected_nodes.contains(sink)) &&
        (sink_tile->isPinNodeLeased(std::get<3>(sink)) ||
         sink_tile->cb.local_busy.local.testBit(std::get<3>(sink))))
        return false;
    RepairSuccessorSearch node_search{device, source, sink, repairCoord(sink),
                                      protected_nodes, detached,
                                      trace ? &search_log : nullptr, !unbound};

    timer.next("source_free_search");
    // Only the contiguous tail after the LAST gap can complete this binding.
    // Decode it once, locally to this repair; do not search from detached
    // islands.
    size_t tail_begin = route->size();
    for (size_t i = 0; i < route->size(); ++i)
        if ((*route)[i].type == Wire::WIRE_GAP)
            tail_begin = i;
    std::vector<RepairNode> suffix;
    if (tail_begin < route->size())
    {
        const auto &gap = (*route)[tail_begin];
        suffix.push_back(repairNode(gap.to, gap.to_node_type, gap.to_node));
        bool valid = true;
        auto append = [&](RepairNode from, RepairNode to)
        {
            const bool connected = node_search.visitSuccessors(
                from, [&](const RepairNode &next) { return next == to; });
            if (suffix.back() != from || !connected)
                valid = false;
            suffix.push_back(to);
        };

        for (size_t i = tail_begin + 1; i < route->size() && valid; ++i)
        {
            const auto &w = (*route)[i];
            if (w.type == Wire::WIRE_ROUTE_EDGE)
            {
                append(repairNode(w.from, w.from_node_type, w.from_node),
                       repairNode(w.to, w.to_node_type, w.to_node));
            }

            else if (w.type == Wire::WIRE_CROSSBAR)
            {
                auto previous = repairNode(
                    w.from, w.pos == 0 ? CB_NODE_LOCAL : CB_NODE_DST, w.local);
                auto add = [&](RepairNode next)
                {
                    append(previous, next);
                    previous = next;
                };

                if (w.joint2 >= 0)
                    add(repairNode(w.from, CB_NODE_JOINT, w.joint2));
                if (w.joint >= 0)
                    add(repairNode(w.from, CB_NODE_JOINT, w.joint));
                if (w.jump >= 0)
                {
                    add(repairNode(w.from, CB_NODE_SRC, w.jump));
                    add(repairNode(w.to, CB_NODE_DST, w.dst));
                }

                else if (i + 2 == route->size())
                    add(sink);
                else
                    valid = false;
            }

            else if (w.type != Wire::WIRE_TILE_PIN || i + 1 != route->size() ||
                     suffix.back() != sink)
            {
                valid = false;
            }

        }

        if (!valid || suffix.back() != sink)
            suffix.clear();
    }

    auto count_source_expansion = [&](const Tile &tile)
    {
        if (!diagnostic_only)
            pnr::countRouteSearchExpansion(
                node_search.repairing && withinRepairFullSearch(tile.coord, node_search.aim)
                    ? pnr::RouteSearchEngine::repair_full
                    : pnr::RouteSearchEngine::repair_fast);
    };

    // Aim at the tail when it makes progress toward the sink. A tail heading
    // back away from the sink remains available to join if the trace reaches it.
    if (!suffix.empty())
    {
        const Coord tail = repairCoord(suffix.front());
        const Coord target = repairCoord(sink);
        if (pnr::routeDistance(tail, target) <= pnr::routeDistance(repairCoord(source), target))
            node_search.aim = tail;
    }

    const RepairNode *retained_exit =
        !unbound && suffix.size() >= 2 && std::get<2>(suffix[1]) == CB_NODE_SRC &&
        repairCoord(suffix[1]) == node_search.aim && detached.contains(suffix[1])
            ? &suffix[1] : nullptr;

    using Step = RepairStep;
    (void)incoming_sources;
    bool free_budget_limited = false;
    timer.add(RepairCounter::source_labels);
    std::vector<Step> steps{{source, -1, 0, 0, -1}};
    SourceLabelMap best{{{source, -1}, 0}};
    int reached = -1;
    int completed_hops = -1;
    std::vector<RepairNode> path;
    size_t reverse_expanded = 0;
    size_t expanded = 0, limited = 0, first_limit_expanded = 0,
           first_limit_queue = 0;
    size_t eligibility_checks = 0, dominated = 0;
    size_t stale_goal_expanded = 0;
    std::unordered_set<int> traced_expanded;

    bool stopped = false;
    int exhausted_dump_index = -1;
    // Every call owns one node lease and one local candidate cursor. A busy
    // candidate is rejected by allowed(); no ancestor traversal is needed.
    auto next_node = [&](auto &&self, int current, int goal, size_t depth,
                         bool terminal_only, size_t label_limit) -> bool
    {
        if (cancelled && cancelled())
        {
            stopped = true;
            return false;
        }

        const Step step = steps[current];
        auto &tile =
            *device.getTile(std::get<0>(step.node), std::get<1>(step.node));
        const pnr::RouteTileVisit entrance{
            step.parent < 0 || repairCoord(steps[step.parent].node) != tile.coord ? &tile : nullptr};
        if (!entrance.accepted)
            return false;
        traceRepairDecision("source_pop", step.node, sink, "expand");
        if (best.at(step.label()) != current)
        {
            timer.add(RepairCounter::stale_source_labels);
            return false;
        }

        if (!pnr::InputRepairBudget::expand())
        {
            stopped = true;
            return false;
        }

        if (trace && goal >= 0 && tile.cb.src_deadend.jump.testBit(goal))
        {
            ++stale_goal_expanded;
            if (stale_goal_expanded <= 10)
                search_log << "SOURCE_STALE_GOAL index=" << current
                           << " parent=" << step.parent
                           << " tile=" << tile.coord.x << ',' << tile.coord.y
                           << " kind=" << std::get<2>(step.node)
                           << " node=" << std::get<3>(step.node)
                           << " goal=" << goal << " hops=" << step.hops << '\n';
        }

        RepairNodeLease lease(tile, step.node, protected_nodes, detached);
        timer.expand(step.node);
        count_source_expansion(tile);
        ++expanded;
        if (trace_frontier)
            traced_expanded.insert(current);
        if (step.node == sink)
        {
            reached = current;
            completed_hops = step.hops;
            return true;
        }

        const auto join = std::find(suffix.begin(), suffix.end(), step.node);
        if (join != suffix.end())
        {
            // Validate the retained continuation with the same live leases.
            // Reconstruct the prefix only after the entire suffix succeeds.
            std::deque<RepairNodeLease> suffix_leases;
            RepairNode previous = step.node;
            int hops = step.hops;
            bool valid = true;
            for (auto next = join + 1; next != suffix.end(); ++next)
            {
                if (cancelled && cancelled())
                {
                    stopped = true;
                    return false;
                }

                if ((terminal_only &&
                     repairCoord(*next) != repairCoord(sink)) ||
                    !allowed(previous, *next))
                {
                    valid = false;
                    break;
                }

                hops += !sameCoord(repairCoord(previous), repairCoord(*next));
                if (hops > max_hops)
                {
                    valid = false;
                    break;
                }

                auto &next_tile =
                    *device.getTile(std::get<0>(*next), std::get<1>(*next));
                suffix_leases.emplace_back(next_tile, *next, protected_nodes,
                                           detached);
                previous = *next;
            }

            if (valid)
            {
                for (int p = current; p >= 0; p = steps[p].parent)
                    path.push_back(steps[p].node);
                std::reverse(path.begin(), path.end());
                path.insert(path.end(), join + 1, suffix.end());
                reached = current;
                completed_hops = hops;
                if (trace)
                {
                    const auto [x, y, kind, id] = step.node;
                    search_log << "SOURCE_SEARCH_SUFFIX tile=" << x << ',' << y
                               << " kind=" << kind << " node=" << id
                               << " prefix_hops=" << step.hops
                               << " suffix_hops=" << hops - step.hops
                               << " total_hops=" << hops
                               << " states=" << steps.size() << '\n';
                }

                return true;
            }

        }

        // No continuation can reach another Tile after using the final hop.
        // This is a caller limit, never evidence for a persistent deadend.
        if (step.hops >= max_hops &&
            !sameCoord(tile.coord, Coord{std::get<0>(sink), std::get<1>(sink)}))
        {
            traceRepairDecision("source_pop", step.node, sink, "hop_limit");
            return false;
        }

        if (!trace_frontier && free_budget_limited &&
            steps.size() >= free_states)
        {
            return false;
        }

        size_t remaining_takeoffs = 0;
        if (step.parent < 0 && !existing_takeoff_only && !suffix.empty())
        {
            // A retained route's old Takeoff can lead into a large region
            // separated from the sink. Share the allowance across the driver
            // exits so reaching that region cannot starve every other exit.
            node_search.visitOrderedSuccessors(step.node, goal, retained_exit,
                [&](const RepairNode &next, int)
                {
                    const auto [x, y, kind, id] = next;
                    auto *target = device.getTile(x, y);
                    if (!target || !target->cb_type || id < 0 || id >= CB_MAX_NODES)
                        return false;
                    const bool busy = repairNodeLeased(target->cb, kind, id) ||
                        (kind == CB_NODE_LOCAL && target->isPinNodeLeased(id));
                    if (local_restriction(*target, next, busy, false).empty())
                        ++remaining_takeoffs;
                    return false;
                });
        }
        bool completed = false;
        const bool stop_choices = node_search.visitOrderedSuccessors(
            step.node, goal, retained_exit,
            [&](const RepairNode &next, int next_goal)
            {
                if (cancelled && cancelled())
                {
                    stopped = true;
                    return true;
                }

                timer.add(RepairCounter::source_edges);
                const bool jump =
                    !sameCoord(repairCoord(step.node), repairCoord(next));
                if (terminal_only && jump)
                    return false;
                const bool terminal_landing =
                    jump && std::get<2>(step.node) == CB_NODE_SRC &&
                    tile.cb.src_deadend.jump.testBit(std::get<3>(step.node));
                const int hops = step.hops + jump;
                if (existing_takeoff_only && step.hops == 0 &&
                    std::get<2>(next) == CB_NODE_SRC &&
                    !protected_nodes.contains(next))
                {
                    traceRepairDecision("source_edge", step.node, next,
                                        "new_takeoff_forbidden");
                    return false;
                }

                // A final crossing to any other Tile cannot reach the sink,
                // even through a retained suffix. Reject it before spending a label.
                if (hops > max_hops ||
                    (!unbound && jump && hops == max_hops &&
                     repairCoord(next) != repairCoord(sink)))
                {
                    traceRepairDecision("source_edge", step.node, next,
                                        "hop_limit");
                    return false;
                }

                if (jump)
                {
                    const Coord landing = repairCoord(next);
                    if (!pnr::RouteTileVisit::available(device.getTile(landing.x, landing.y)))
                        return false;
                }

                const int cost = step.cost + 1 + 4 * jump;
                // A LOCAL or JOINT can lead to several selected exits. Compare
                // the cost only against labels with the same downstream choice.
                const auto label = std::pair{next, next_goal};
                const auto found = best.find(label);
                const bool redundant = found != best.end() &&
                                       steps[found->second].cost <= cost &&
                                       steps[found->second].hops <= hops;
                if (redundant && !trace_frontier)
                {
                    timer.add(RepairCounter::source_seen);
                    ++dominated;
                    traceRepairDecision("source_edge", step.node, next,
                                        "dominated");
                    return false;
                }

                ++eligibility_checks;
                if (std::get<2>(step.node) == CB_NODE_SRC &&
                    tile.cb.src_deadend.jump.testBit(std::get<3>(step.node)) &&
                    repairCoord(next) != repairCoord(sink))
                    return false;
                if (std::get<2>(next) == CB_NODE_SRC)
                {
                    auto *next_tile =
                        device.getTile(std::get<0>(next), std::get<1>(next));
                    if (next_tile &&
                        pnr::TraceRouteForward::isDeadend(
                            *next_tile, std::get<3>(next),
                            Coord{std::get<0>(sink), std::get<1>(sink)}))
                    {
                        traceRepairDecision("source_edge", step.node, next,
                                            "persistent_src_deadend");
                        return false;
                    }

                }

                if (!allowed(step.node, next))
                    return false;

                // Spend a label only when the remaining physical hops could reach the sink.
                if (!unbound && jump && hops == max_hops - 1 && repairCoord(next) != sink_tile->coord)
                {
                    const Coord landing = repairCoord(next);
                    const auto *landing_tile = device.getTile(landing.x, landing.y);
                    if (!landing_tile || !hasLastRepairHop(*landing_tile, *sink_tile))
                    {
                        traceRepairDecision("source_edge", step.node, next, "sink_outside_remaining_hops");
                        return false;
                    }

                }

                if (trace_frontier)
                {
                    const auto [nx, ny, nkind, nid] = next;
                    search_log << "SOURCE_SEARCH_EDGE from=" << current
                               << " tile=" << nx << ',' << ny << " kind=" << nkind
                               << " node=" << nid << '\n';
                }

                if (redundant)
                {
                    timer.add(RepairCounter::source_seen);
                    ++dominated;
                    traceRepairDecision("source_edge", step.node, next,
                                        "dominated");
                    return false;
                }

                if (steps.size() >= label_limit)
                {
                    if (label_limit < free_states)
                        return true;
                    timer.add(RepairCounter::source_limit);
                    free_budget_limited = true;
                    if (budget_limited)
                        *budget_limited = true;
                    traceRepairDecision("source_edge", step.node, next,
                                        "state_limit");
                    if (limited++ == 0)
                    {
                        first_limit_expanded = expanded;
                        first_limit_queue = depth;
                    }

                    if (trace_frontier)
                    {
                        const auto [nx, ny, nkind, nid] = next;
                        search_log << "SOURCE_SEARCH_LIMIT from=" << current
                                   << " tile=" << nx << ',' << ny
                                   << " kind=" << nkind << " node=" << nid
                                   << " cost=" << cost << " hops=" << hops << '\n';
                    }

                    // Recursive search has no queued children left to finish.
                    // No later candidate can obtain a label after this cap.
                    return true;
                }

                const size_t choices = remaining_takeoffs ? remaining_takeoffs-- : 1;
                const size_t next_limit = choices == 1 ? label_limit : steps.size() +
                    std::max<size_t>(1, (label_limit - steps.size()) / choices);
                const int n = steps.size();
                best[label] = n;
                steps.push_back({next, current, hops, cost, next_goal});
                timer.add(RepairCounter::source_labels);
                traceRepairDecision("source_edge", step.node, next, "enqueue");
                completed = self(self, n, next_goal, depth + 1,
                                 terminal_only || terminal_landing, next_limit);
                if (!completed && !stopped && next_limit < label_limit && steps.size() == next_limit)
                    traceRepairDecision("source_edge", step.node, next, "takeoff_allowance");
                return completed || stopped || free_budget_limited ||
                    (label_limit < free_states && steps.size() >= label_limit);
            });
        if (stop_choices)
            return completed;

        if (std::get<2>(step.node) == CB_NODE_SRC)
        {
            const char *tile_filter =
                std::getenv("SCALEPNR_DEBUG_SOURCE_TILE_STATE");
            int filter_x = 0, filter_y = 0;
            if (trace && exhausted_dump_index < 0 && tile_filter &&
                (std::sscanf(tile_filter, "%d,%d", &filter_x, &filter_y) != 2 ||
                 (tile.coord.x == filter_x && tile.coord.y == filter_y)))
                exhausted_dump_index = current;
        }

        return false;
    };

    if (takeoff)
    {
        const Wire &first = takeoff->wire;
        if (first.from != repairCoord(source) ||
            first.local != std::get<3>(source) || first.pos != 0 ||
            (first.from != first.to && max_hops == 0))
            return false;
        const pnr::RouteTileVisit source_visit{device.getTile(first.from.x, first.from.y)};
        if (!source_visit.accepted)
            return false;
        std::array<std::optional<RepairNodeLease>, 4> prefix_leases;
        size_t lease_count = 0;
        const auto append = [&](Coord coord, int kind, int id, int hops)
        {
            const auto node = repairNode(coord, kind, id);
            auto *tile = device.getTile(coord.x, coord.y);
            if (!tile || steps.size() >= free_states ||
                !allowed(steps.back().node, node, takeoff->released))
                return false;
            const int index = static_cast<int>(steps.size());
            best[{node, -1}] = index;
            steps.push_back({node, index - 1, hops, 0, -1});
            prefix_leases[lease_count++].emplace(*tile, node, protected_nodes, detached);
            timer.add(RepairCounter::source_labels);
            return true;
        };

        if ((first.joint2 >= 0 && !append(first.from, CB_NODE_JOINT, first.joint2, 0)) ||
            (first.joint >= 0 && !append(first.from, CB_NODE_JOINT, first.joint, 0)) ||
            !append(first.from, CB_NODE_SRC, first.jump, 0) ||
            !append(first.to, CB_NODE_DST, first.dst, first.from != first.to))
            return false;
        next_node(next_node, static_cast<int>(steps.size()) - 1, -1, 1, false, free_states);
        takeoff->remaining_states -= steps.size();
    }

    else
    {
        if (reverse_index && !unbound && !existing_takeoff_only && !diagnostic_only &&
            !suffix.empty() && free_states >= 4)
        {
            timer.next("source_reverse_angle");
            const size_t allowance = free_states / 4;
            auto eligible = [&](const RepairNode &from, const RepairNode &to)
                { return allowed(from, to); };
            RetainedSourceTrace reverse{source, *reverse_index, cancelled, eligible, timer, allowance};
            if (reverse.connect(suffix, detached, max_hops, path))
            {
                reached = 0;
                completed_hops = 0;
                for (size_t i = 1; i < path.size(); ++i)
                    completed_hops += repairCoord(path[i - 1]) != repairCoord(path[i]);
            }

            reverse_expanded = allowance - reverse.remaining;
            free_states -= reverse_expanded;
            timer.next("source_free_search");
        }

        if (reached < 0)
            next_node(next_node, 0, -1, 1, false, free_states);
    }

    if (stopped)
        return false;
    // Audit registered ownership after the recursive leases have unwound.
    // A live trace's own occupation must not be reported as orphan routing.
    if (exhausted_dump_index >= 0)
    {
        const auto &node = steps[exhausted_dump_index].node;
        auto &tile = *device.getTile(std::get<0>(node), std::get<1>(node));
        std::vector<rtl::Net *> owners{&net};
        for (const auto &ref : tile.routedNets)
            if (ref.peer && std::find(owners.begin(), owners.end(), ref.peer) ==
                                owners.end())
                owners.push_back(ref.peer);
        std::ostringstream state;
        const auto audit = auditTileCongestion(tile, state, owners);
        search_log << "SOURCE_EXHAUSTED_TILE_STATE index="
                   << exhausted_dump_index
                   << " phase=after_trace owner_nets=" << owners.size() << '\n'
                   << state.str() << "SOURCE_EXHAUSTED_TILE_AUDIT orphan="
                   << audit.orphan_leases << " missing=" << audit.missing_leases
                   << '\n';
    }

    if (std::getenv("SCALEPNR_DEBUG_ROUTE_REPAIR"))
        std::fprintf(stderr,
                     "REPAIR source states=%zu limit=%zu reached=%d hops=%d "
                     "eligibility_checks=%zu parent_checks=%zu dominated=%zu\n",
                     steps.size(), free_states, reached >= 0, completed_hops,
                     eligibility_checks, size_t{0}, dominated);
    if (trace)
    {
        search_log << "SOURCE_SEARCH end states=" << steps.size()
                   << " reverse_expanded=" << reverse_expanded
                   << " stale_goal_expanded=" << stale_goal_expanded
                   << " unique=" << best.size() << " expanded=" << expanded
                   << " budget_rejections=" << limited
                   << " first_limit_expanded=" << first_limit_expanded
                   << " first_limit_queue=" << first_limit_queue
                   << " reached=" << (reached >= 0)
                   << " terminal_leaf_rejections=" << terminal_leaf_rejections
                   << '\n';
        for (size_t i = 0; i < steps.size() && trace_frontier; ++i)
        {
            const auto &s = steps[i];
            const auto [x, y, kind, id] = s.node;
            search_log << "SOURCE_SEARCH_NODE index=" << i
                       << " parent=" << s.parent << " tile=" << x << ',' << y
                       << " kind=" << kind << " node=" << id
                       << " cost=" << s.cost << " hops=" << s.hops
                       << " goal=" << s.goal
                       << " expanded=" << traced_expanded.count(i)
                       << " best=" << (best.at(s.label()) == int(i)) << '\n';
        }

        search_log.flush();
    }

    std::vector<fpga::RouteCutNode> grounding_cuts, released;
    std::optional<pnr::GroundingTerminalPath> grounded_entry;
    timer.next("source_short_completion");
    if (reached >= 0 && path.empty())
    {
        for (int p = reached; p >= 0; p = steps[p].parent)
            path.push_back(steps[p].node);
        std::reverse(path.begin(), path.end());
    }

    else if (reached < 0 && grounding_preemption && !takeoff)
    {
        // Extend reached free states through the sink's exact final entry.
        // The occupied part can only be that CB's DST and terminal JOINTs.
        auto try_terminal = [&](int current, std::vector<RepairNode> tail,
                                pnr::GroundingTerminalPath entry)
        {
            if (cancelled && cancelled())
                return false;
            std::vector<RepairNode> candidate;
            for (int p = current; p >= 0; p = steps[p].parent)
                candidate.push_back(steps[p].node);
            std::reverse(candidate.begin(), candidate.end());
            pnr::GroundingReplacement request{
                .prefix = candidate,
                .tail = tail,
                .prefix_hops = steps[current].hops,
                .max_hops = max_hops,
                .allowed = [&](const RepairNode &from, const RepairNode &to,
                               const std::vector<fpga::RouteCutNode> &cuts)
                { return allowed(from, to, cuts); },
                .preview = [&](const std::vector<fpga::RouteCutNode> &,
                               std::vector<fpga::RouteCutNode> &preview)
                {
                    return grounding_preemption(*sink_tile, std::get<3>(sink),
                                                entry, false, preview);
                }};
            auto checked = pnr::tryGroundingReplacement(request);
            if (!checked.success)
                return false;
            candidate = std::move(checked.path);
            auto &cuts = checked.cuts;
            auto &preview = checked.released;
            if (trace)
            {
                search_log << "SOURCE_GROUNDING_WITNESS current=" << current
                           << " hops=" << checked.hops
                           << " cuts=" << cuts.size() << '\n';
                for (const auto &node : candidate)
                {
                    const auto [x, y, kind, id] = node;
                    search_log << "SOURCE_GROUNDING_NODE tile=" << x << ',' << y
                               << " kind=" << kind << " node=" << id << '\n';
                }

                for (const auto &cut : cuts)
                    search_log << "SOURCE_GROUNDING_CUT tile=" << cut.tile.x
                               << ',' << cut.tile.y << " kind=" << int(cut.type)
                               << " node=" << cut.node << '\n';
                std::unordered_set<rtl::Net *> logged;
                for (const auto &owner : findNetRouteCutVictims(cuts))
                    if (logged.insert(owner.net).second)
                        dumpNetRouteHistory(*owner.net, search_log);
                search_log.flush();
            }

            path = std::move(candidate);
            grounded_entry = entry;
            grounding_cuts = std::move(cuts);
            released = std::move(preview);
            return true;
        };

        auto &cb = *sink_tile->cb_type;
        const int local = std::get<3>(sink);
        auto terminal = [&](int current, int dst, bool append_dst)
        {
            std::vector<RepairNode> tail;
            if (append_dst)
                tail.push_back(repairNode(sink_tile->coord, CB_NODE_DST, dst));
            return pnr::localSearch(cb, pnr::LocalSearchDirection::input,
                local, dst, {}, [&](pnr::LocalPath path)
                {
                    if (path.joint2 >= 0 && path.joint2 == path.joint)
                        return false;
                    auto complete = tail;
                    if (path.joint2 >= 0)
                        complete.push_back(repairNode(sink_tile->coord, CB_NODE_JOINT,
                                                      path.joint2));
                    if (path.joint >= 0)
                        complete.push_back(repairNode(sink_tile->coord, CB_NODE_JOINT,
                                                      path.joint));
                    complete.push_back(sink);
                    return try_terminal(current, std::move(complete),
                                        {dst, path.joint, path.joint2});
                }, pnr::LocalPathOrder::by_first_joint);
        };

        for (size_t i = 0; i < steps.size() && path.empty(); ++i)
        {
            if (cancelled && cancelled())
                return false;
            const auto [x, y, kind, id] = steps[i].node;
            if (best.at(steps[i].label()) != int(i))
                continue;
            if (kind == CB_NODE_DST && sameCoord({x, y}, sink_tile->coord))
                terminal(i, id, false);
            if (kind != CB_NODE_SRC)
                continue;
            auto *tile = device.getTile(x, y);
            for (const auto &target : device.resolveJumpTargets(*tile, id))
            {
                if (target.tile == sink_tile && target.dst_node >= 0 &&
                    terminal(i, target.dst_node, true))
                    break;
            }

        }
    }

    if (path.empty() || (cancelled && cancelled()))
        return false;
    // An opt-in failed-task probe uses exactly the production owner policy and
    // full replacement validation, but must stop before cutting or leasing.
    if (diagnostic_only)
    {
        if (trace)
        {
            search_log << "SOURCE_DIAGNOSTIC_COMPLETE nodes=" << path.size()
                       << " cuts=" << grounding_cuts.size()
                       << " cost_scale=" << cost_scale
                       << " max_states=" << max_states << '\n';
            for (const auto &n : path)
            {
                const auto [x, y, kind, id] = n;
                search_log << "SOURCE_DIAGNOSTIC_NODE tile=" << x << ',' << y
                           << " kind=" << kind << " node=" << id << '\n';
            }

        }

        return true;
    }

    timer.next("source_commit");
    // Compress ordinary hops into the existing representation so branch
    // discovery and preemption retain their normal transit/Takeoff distinction.
    // Unusual intra-CB continuations use existing explicit numeric graph edges.
    std::vector<Wire> replacement{route->front()};
    for (size_t i = 0; i + 1 < path.size();)
    {
        size_t end = i + 1;
        std::vector<int> joints;
        while (end < path.size() &&
               sameCoord(repairCoord(path[end]), repairCoord(path[i])) &&
               std::get<2>(path[end]) == CB_NODE_JOINT)
        {
            joints.push_back(std::get<3>(path[end++]));
        }

        const bool input = std::get<2>(path[i]) == CB_NODE_DST ||
                           (i == 0 && path[i] == source);
        const bool hop =
            end + 1 < path.size() && std::get<2>(path[end]) == CB_NODE_SRC &&
            sameCoord(repairCoord(path[end]), repairCoord(path[i])) &&
            std::get<2>(path[end + 1]) == CB_NODE_DST;
        const bool terminal =
            end + 1 == path.size() && path[end] == sink &&
            sameCoord(repairCoord(path[end]), repairCoord(path[i]));
        if (input && joints.size() <= 2 && (hop || terminal))
        {
            Wire w;
            w.from = repairCoord(path[i]);
            w.local = std::get<3>(path[i]);
            w.pos = i == 0 ? 0 : 1;
            if (!joints.empty())
                w.joint = joints.back();
            if (joints.size() == 2)
                w.joint2 = joints.front();
            if (hop)
            {
                w.jump = w.route_jump = std::get<3>(path[end]);
                w.dst = std::get<3>(path[end + 1]);
                w.to = repairCoord(path[end + 1]);
                w.owns_landing = true;
                i = end + 1;
            }

            else
            {
                w.to = w.from;
                i = end;
            }

            replacement.push_back(w);
        }

        else
        {
            Wire w;
            w.type = Wire::WIRE_ROUTE_EDGE;
            w.from = repairCoord(path[i]);
            w.to = repairCoord(path[i + 1]);
            w.from_node_type = std::get<2>(path[i]);
            w.from_node = std::get<3>(path[i]);
            w.to_node_type = std::get<2>(path[i + 1]);
            w.to_node = std::get<3>(path[i + 1]);
            replacement.push_back(w);
            ++i;
        }

    }

    replacement.push_back(route->back());
    auto lease_path = [&]
    {
        for (const auto &n : path)
        {
            auto [x, y, kind, id] = n;
            auto &cb = device.getTile(x, y)->cb;
            switch (kind)
            {
            case CB_NODE_LOCAL:
                if (n != source)
                    cb.local_busy.local.setBit(id);
                break;
            case CB_NODE_JOINT:
                cb.joint_busy.jump.setBit(id);
                break;
            case CB_NODE_SRC:
                cb.src_busy.jump.setBit(id);
                break;
            case CB_NODE_DST:
                cb.dst_busy.jump.setBit(id);
                break;
            }

        }

    };

    if (unbound)
    {
        // A new task uses the same bounded numeric search, without
        // manufacturing an incomplete registered route. The complete projected
        // path must pass before any transit cuts, just as for a retained-route
        // repair. There is no detached tail to repoint, and no mutation on a
        // failed preview.
        size_t storage = binding.to->wires.size();
        const auto existing =
            net.findRouteBinding(binding.from, binding.to, binding.from_port,
                                 binding.to_port, binding.route_name);
        if (existing.index < net.routes.size())
        {
            auto &old = net.routes[existing.index];
            const auto *slot = routeBindingStorage(old);
            const bool uninstalled =
                !old.owner &&
                old.route_index == std::numeric_limits<size_t>::max();
            if (slot ? !slot->empty() : !uninstalled)
                return false;
            // Unrouting keeps the logical binding. Reuse its empty physical
            // slot when owned by this sink, rather than accumulating abandoned
            // vectors.
            if (old.owner == binding.to)
                storage = old.route_index;
        }

        if (takeoff)
            return false;
        for (size_t i = 1; i < path.size(); ++i)
            if (!allowed(path[i - 1], path[i], released))
                return false;
        if (cancelled && cancelled())
            return false;
        if (grounded_entry &&
            !grounding_preemption(*sink_tile, std::get<3>(sink), *grounded_entry,
                                  true, released))
            return false;
        RouteHistoryScope history(&net, __func__);
        replacement.front().shared = true;
        if (storage == binding.to->wires.size())
            binding.to->wires.push_back(std::move(replacement));
        else
            binding.to->wires[storage] = std::move(replacement);
        lease_path();
        sink_tile->pin_state.leased_nodes.setBit(std::get<3>(sink));
        const size_t installed = attachNetRoute(
            net, *binding.to, storage, binding.from, binding.to,
            binding.from_port, binding.to_port, binding.route_name);
        registerNetRouteTiles(net, binding.to->wires[storage], installed);
        timer.success = true;
        return true;
    }

    bool rejoined = false;
    for (size_t i = 1; i < path.size(); ++i)
    {
        const auto old = inputs.find(path[i]);
        rejoined |=
            detached.contains(path[i]) && old != inputs.end() &&
            (old->second.size() != 1 || !old->second.count(path[i - 1]));
    }

    if (!rejoined)
        terminal_group = {{&net, index}};


    std::vector<SourceEdit> edits;
    std::unordered_set<const rtl::NetRouteBinding *> excluded;
    for (const auto &ref : terminal_group)
    {
        auto &b = ref.net->routes[ref.binding_index];
        auto *old = routeBindingStorage(b);
        if (!old || old->empty())
            return false;
        excluded.insert(&b);
        // Aliases can register the same stored vector more than once.
        if (std::any_of(edits.begin(), edits.end(),
                        [&](const auto &e) { return e.route == old; }))
            continue;
        auto next = replacement;
        // Keep source ownership only when the replacement uses that same pin.
        // A prefix repair may select another mapped output LOCAL; copying the
        // old endpoint then records a disconnected route and leases the wrong
        // pin.
        if (sameCoord(old->front().from, route->front().from) &&
            old->front().local == route->front().local)
            next.front() = old->front();
        else
            next.front().shared = false;
        // A relocated input can retain only a source prefix, with no old sink
        // endpoint. Keep the newly resolved input in that case, not its last
        // hop.
        if (old->size() > 1 && old->back().type == Wire::WIRE_TILE_PIN)
            next.back() = old->back();
        for (auto &w : next)
        {
            if (!edits.empty())
                w.shared = true;
        }

        edits.push_back({ref.net, ref.binding_index, old, std::move(next)});
    }

    if (edits.empty())
        return false;
    if (rejoined)
    {
        // Keep exactly one owner for the common input even when an RTL alias
        // happens to be enumerated first. Preserve borrowed source pins: taking
        // ownership of one would spuriously promote siblings on a later repair.
        edits.front().next.back().shared = false;
        edits.front().next.front().shared = std::all_of(
            edits.begin(), edits.end(),
            [&](const auto &e)
            {
                return e.route->front().shared &&
                       sameCoord(e.route->front().from, route->front().from) &&
                       e.route->front().local == route->front().local;
            });
    }

    // All validation precedes mutation. In particular, no incomplete wandering
    // suffix is installed. A terminal transit cut is applied only after the
    // complete replacement passes projected occupancy and packed-input checks.
    const auto &cut_releases = takeoff ? takeoff->released : released;
    for (size_t i = 1; i < path.size(); ++i)
        if (!allowed(path[i - 1], path[i], cut_releases))
            return false;
    if (cancelled && cancelled())
        return false;
    if (grounded_entry &&
        !grounding_preemption(*sink_tile, std::get<3>(sink), *grounded_entry,
                              true, released))
        return false;
    if (takeoff && !takeoff->cut())
        return false;
    RouteHistoryScope history(&net, __func__);
    for (const auto &e : edits)
        preserveSurvivingSourcePrefix(*e.net, e.index, &excluded);
    for (auto &e : edits)
        e.route->swap(e.next);
    lease_path();
    if (endpoints)
        sink_tile->pin_state.leased_nodes.setBit(std::get<3>(sink));
    // Register the replacement before releasing old leases, including old
    // islands: live owners in other bindings must keep every shared resource.
    for (const auto &ref : terminal_group)
        registerNetRouteTiles(
            *ref.net, *routeBindingStorage(ref.net->routes[ref.binding_index]),
            ref.binding_index);
    std::vector<const std::vector<Wire> *> removed;
    for (const auto &e : edits)
        removed.push_back(&e.next);
    releaseRouteLeases(removed);
    for (const auto &e : edits)
    {
        if (sameCoord(e.next.front().from, e.route->front().from) &&
            e.next.front().local == e.route->front().local)
            continue;
        // Ordinary Takeoff cleanup releases CB usage but retains the output PIN
        // reservation. This endpoint changed, so release that old reservation
        // as well, through the live-owner check that protects surviving
        // siblings.
        releaseRouteFragmentLease(std::vector<Wire>{e.next.front()}, 0);
    }

    for (const auto &ref : terminal_group)
        for (const auto &e : edits)
            if (routeBindingStorage(ref.net->routes[ref.binding_index]) ==
                e.route)
                refreshNetRouteTiles(*ref.net, {e.next});
    if (!grounding_cuts.empty() && std::getenv("SCALEPNR_DEBUG_ROUTE_REPAIR"))
        std::fprintf(
            stderr,
            "REPAIR source grounding net=%s binding=%zu cuts=%zu complete=1\n",
            net.name.c_str(), index, grounding_cuts.size());
    timer.success = true;
    return true;
}
// Search from the real driver to complete a partially routed binding, joining a usable retained tail.
// Called by RouteDesign::repairTaskGapsImpl(), RouteRepair::run(), auditRouteCompletion(),
// completeNetRouteFromSource(), previewUnboundNetRoute() and routeUnboundWithPolicies().

// Read-only replay at the ACTUAL failure snapshot, without a net-name filter.
// Called by RouteDesign::failRouting(), with calls in basic_detour.cpp, fanout_gap_replay.cpp and source_candidate_inputs.cpp.
bool fpga::auditRouteCompletion(rtl::Net &net,
                                const rtl::NetRouteBinding &binding,
                                const Wire &source, const Wire &sink,
                                std::ostream &out,
                                const RepairGroundingPreemption &preemption,
                                size_t frontier_states, size_t probe_states,
                                int max_hops, bool capture_probe_frontier)
{
    if (!binding.from || !binding.to || binding.from_port.empty() ||
        binding.to_port.empty() || !frontier_states || !probe_states ||
        frontier_states > 8000000 || probe_states > 8000000)
        return false;
    const auto found =
        net.findRouteBinding(binding.from, binding.to, binding.from_port,
                             binding.to_port, binding.route_name);
    const auto *stored = found.index < net.routes.size()
                             ? routeBindingStorage(net.routes[found.index])
                             : nullptr;
    // A relocated sink can retain only a source prefix (or an empty slot).
    // Such a binding has no stored destination endpoint to audit. Inspect a
    // complete source-to-current-sink alternative without registering endpoints
    // or mutating that retained prefix, just as for an unbound diagnostic.
    const bool retained = stored && stored->size() >= 2 &&
                          stored->front().type == Wire::WIRE_TILE_PIN &&
                          stored->back().type == Wire::WIRE_TILE_PIN;
    // A retained task must use its real tree, including its already-owned sink.
    if (retained)
    {
        const auto *route = routeBindingStorage(net.routes[found.index]);
        if (!route || route->size() < 2 ||
            route->front().type != Wire::WIRE_TILE_PIN ||
            route->back().type != Wire::WIRE_TILE_PIN ||
            !sameCoord(route->front().from, source.from) ||
            route->front().local != source.local ||
            !sameCoord(route->back().from, sink.from) ||
            route->back().local != sink.local)
            return false;
        // Keep the retained fragments beside the numeric frontier for offline
        // replay.
        dumpNetRouteHistory(net, out);
    }

    const std::vector<Wire> endpoints{source, sink};
    auto probe = [&](size_t states, bool frontier)
    {
        return RouteRepair::repairFromSource(
            net, retained ? found.index : std::numeric_limits<size_t>::max(),
            {}, states, max_hops, preemption, retained ? nullptr : &binding,
            retained ? nullptr : &endpoints, false, true, 1, &out, frontier);
    };

    // These are all diagnostic_only calls: even a fully validated free route
    // or legal endpoint cut stops before touching leases, bindings or victims.
    if (probe(frontier_states, true))
        return true;
    // Large failure captures are opt-in; keep their eligible arcs as well as
    // the witness so a replay does not turn a cut-only path into a free path.
    return probe_states > frontier_states &&
           probe(probe_states, capture_probe_frontier);
}

// Read-only complete-path probe for a proposed SOURCE relocation, whose old source tree will be invalidated on commit.
// Used in destination_output_island.cpp.
bool fpga::previewUnboundNetRoute(rtl::Net &net,
                                  const rtl::NetRouteBinding &binding,
                                  const Wire &source, const Wire &sink,
                                  const std::function<bool()> &cancelled,
                                  size_t max_states, int max_hops,
                                  const RepairGroundingPreemption &preemption,
                                  bool *budget_limited)
{
    if (budget_limited)
        *budget_limited = false;
    const std::vector<Wire> endpoints{source, sink};
    return RouteRepair::repairFromSource(
        net, std::numeric_limits<size_t>::max(), cancelled, max_states,
        max_hops, preemption, &binding, &endpoints, false, true, 1, nullptr,
        false, false, {}, budget_limited, true);
}

namespace
{
// Attempt an unbound connection with the supplied repair policies and search limits.
// Called by routeUnboundNetFromSource().
bool routeUnboundWithPolicies(
    rtl::Net &net, const rtl::NetRouteBinding &binding, const Wire &source,
    const Wire &sink, const std::function<bool()> &cancelled, size_t max_states,
    int max_hops, const RepairGroundingPreemption &grounding_preemption,
    const RepairIncomingSources &incoming_sources, bool *budget_limited)
{
    if (budget_limited)
        *budget_limited = false;
    if (!binding.from || !binding.to || binding.from_port.empty() ||
        binding.to_port.empty())
        return false;
    const auto existing =
        net.findRouteBinding(binding.from, binding.to, binding.from_port,
                             binding.to_port, binding.route_name);
    if (existing.index < net.routes.size())
    {
        auto &old = net.routes[existing.index];
        const auto *slot = routeBindingStorage(old);
        // Shared-prefix repair retires aliased storage without deleting the
        // logical connection. Its explicit uninstalled sentinel needs a new
        // slot. Other dangling indices/owners remain corruption, never free
        // fabric.
        const bool uninstalled =
            !old.owner && old.route_index == std::numeric_limits<size_t>::max();
        if (slot ? !slot->empty() : !uninstalled)
            return false;
    }

    const std::vector<Wire> endpoints{source, sink};
    // Prefer the existing tree, then allow a new departure. These are distinct
    // ownership policies; each call handles free tracing before its Grounding.
    auto attempt = [&](bool existing, bool fast)
    {
        return RouteRepair::repairFromSource(
            net, std::numeric_limits<size_t>::max(), cancelled, max_states,
            max_hops, grounding_preemption, &binding, &endpoints, existing,
            false, 1, nullptr, false, fast, incoming_sources, budget_limited, false);
    };

    if (attempt(true, true) ||
        (!(cancelled && cancelled()) && attempt(false, true)))
        return true;
    if (sourceFreeStateLimit(max_states) >= max_states ||
        (cancelled && cancelled()))
        return false;
    return attempt(true, false) ||
           (!(cancelled && cancelled()) && attempt(false, false));
}

} // namespace

// Route an unbound sink from its physical source under the selected search policies.
// Used in basic_detour.cpp, basic_free_detour.cpp, basic_grounding_detour.cpp, basic_local_templates.cpp,
// basic_search_budget.cpp, fanout_gap_replay.cpp, fanout_numeric_grounding.cpp, fanout_numeric_seed.cpp,
// fanout_search_budget.cpp, fanout_transit_local.cpp, moving_test.cpp, moving_tile_reentry.cpp,
// repair_trace_snapshots.cpp, source_candidate_inputs.cpp and source_fallback_precedence.cpp.
bool fpga::routeUnboundNetFromSource(
    rtl::Net &net, const rtl::NetRouteBinding &binding, const Wire &source,
    const Wire &sink, const std::function<bool()> &cancelled, size_t max_states,
    int max_hops, const RepairGroundingPreemption &preemption,
    const RepairIncomingSources &incoming_sources, bool *budget_limited)
{
    return routeUnboundWithPolicies(net, binding, source, sink, cancelled,
                                    max_states, max_hops, preemption,
                                    incoming_sources, budget_limited);
}

// Preliminary Moving completion from the actual source of a retained GAP.
// Called by RouteDesign::repairTaskGapsImpl(), with calls in 6.2_finish_source_restart_preemption.cpp, fanout_gap_replay.cpp and moving_test.cpp.
bool fpga::completeNetRouteFromSource(
    rtl::Net &net, size_t binding_index, const std::function<bool()> &cancelled,
    size_t max_states, int max_hops,
    const RepairGroundingPreemption &preemption,
    const RepairIncomingSources &incoming_sources)
{
    if (binding_index >= net.routes.size())
        return false;
    const auto *route = routeBindingStorage(net.routes[binding_index]);
    if (!route || !hasRouteGaps(*route))
        return false;
    // One angle-led trace owns the attempt. Its bounded endpoint completion
    // validates cuts only after free continuations; do not restart a FIFO,
    // reverse frontier, or a different cost-weighted source search here.
    return RouteRepair::repairFromSource(
        net, binding_index, cancelled, max_states, max_hops, preemption,
        nullptr, nullptr, false, false, 1, nullptr, false, false,
        incoming_sources);
}

// Run gap repair for the requested binding under the caller's limits and preemption policy.
// Called by RouteDesign::repairTaskGapsImpl(), with calls in 5.2_join_retained_fragment.cpp,
// 6.1_close_nearby_gap.cpp, 6.2_finish_source_restart_preemption.cpp, basic_grounding_detour.cpp,
// fanout_complete_input.cpp, fanout_docking_owner.cpp, fanout_gap_replay.cpp, fanout_shared_terminal_gap.cpp,
// fanout_source_priority.cpp, moving_test.cpp, partial_preemption.cpp and source_fallback_precedence.cpp.
bool fpga::repairNetRouteGaps(
    rtl::Net &net, size_t binding_index, const std::function<bool()> &cancel,
    size_t max_states, int max_hops,
    const std::function<void(Tile &)> &audit_failure,
    const RepairGroundingPreemption &grounding_preemption,
    const RepairIncomingSources &incoming_sources)
{
    RouteRepair repair(net, binding_index, cancel, max_states, max_hops,
                       audit_failure, grounding_preemption, incoming_sources);
    return repair.run();
}

// Bind a repair search to its net, binding, cancellation callback and search limits.
// Called by repairNetRouteGaps().
RouteRepair::RouteRepair(
    rtl::Net &net, size_t binding_index, const std::function<bool()> &cancel,
    size_t max_states, int max_hops,
    const std::function<void(Tile &)> &audit_failure,
    const RepairGroundingPreemption &grounding_preemption,
    const RepairIncomingSources &incoming_sources)
    : net(net), binding_index(binding_index), cancel(cancel),
      max_states(max_states), max_hops(max_hops), audit_failure(audit_failure),
      grounding_preemption(grounding_preemption),
      incoming_sources(incoming_sources)
{
}

// Ground a cut binding from a completed sibling already passing through its sink Tile.
// Called by RouteRepair::run().
static bool groundFromSiblingLanding(rtl::Net &net, size_t index, std::vector<Wire> &route)
{
    const auto &binding = net.routes[index];
    if (route.size() < 2 || route.front().type != Wire::WIRE_TILE_PIN ||
        route.back().type != Wire::WIRE_TILE_PIN || route.back().shared)
        return false;
    const Wire &pin = route.back();
    auto *tile = Device::current().getTile(pin.from.x, pin.from.y);
    if (!tile || !tile->cb_type || !tile->isPinNodeLeased(pin.local))
        return false;

    const NodeMask blocked = tile->cb.joint_busy.jump |
                             packedInputJointReservations(*tile, binding.to, binding.to_port);
    for (const auto &entry : pnr::localSearchEntries(*tile->cb_type, pin.local))
    {
        if (!tile->cb.dst_busy.jump.testBit(entry.dst) ||
            !pnr::terminalEntryAvoidsReservedJoints(entry.joint, entry.joint2, blocked))
            continue;
        const auto owners = findNetOwnersByNode(*tile, CB_NODE_DST, entry.dst);
        if (std::ranges::any_of(owners, [&](const NetRouteRef &ref)
            {
                const auto &other = ref.net->routes[ref.binding_index];
                return !rtl::sameRouteSource(binding.from, binding.from_port, other.from, other.from_port);
            }))
            continue;
        for (const auto &ref : owners)
        {
            const auto *base = routeBindingStorage(ref.net->routes[ref.binding_index]);
            if (!base || !isRouteComplete(*base) || base->front().type != Wire::WIRE_TILE_PIN ||
                base->front().from != route.front().from || base->front().local != route.front().local)
                continue;
            const auto arrival = std::ranges::find_if(*base, [&](const Wire &hop)
            {
                return hop.to == tile->coord && !hop.landing_unrouted && routeLandingDst(hop) == entry.dst;
            });
            if (arrival == base->end())
                continue;
            // Repointing an input shared by another binding requires a group replacement.
            if (!repairBoundaryIsUnshared(net, index, *tile, CB_NODE_LOCAL, pin.local))
                return false;

            preserveSurvivingSourcePrefix(net, index);
            std::vector<Wire> replacement(base->begin(), std::next(arrival));
            for (auto &wire : replacement)
                wire.shared = true;
            Wire terminal;
            terminal.from = terminal.to = tile->coord;
            terminal.pos = pnr::route_detail::ROUTE_POS_FORK;
            terminal.local = entry.dst;
            terminal.joint = entry.joint;
            terminal.joint2 = entry.joint2;
            replacement.push_back(terminal);
            replacement.push_back(pin);
            route.swap(replacement);
            if (entry.joint >= 0)
                tile->cb.joint_busy.jump.setBit(entry.joint);
            if (entry.joint2 >= 0)
                tile->cb.joint_busy.jump.setBit(entry.joint2);
            registerNetRouteTiles(net, route, index);
            releaseRouteLeases(replacement);
            refreshNetRouteTiles(net, {replacement});
            PNR_LOG1("ROUT", "Repair grounded from sibling: net='{}' sibling='{}' tile=({},{}) dst={} pin={}",
                     binding.route_name, ref.net->routes[ref.binding_index].route_name,
                     tile->coord.x, tile->coord.y, entry.dst, pin.local);
            return true;
        }
    }
    return false;
}

// Close retained gaps and publish the replacement to each affected binding.
// Used by repairNetRouteGaps() and RouteDesign::repairTaskGapsImpl().
bool RouteRepair::run(pnr::BackwardResolveIndex *reverse_index)
{
    const pnr::RouteTileVisit::Attempt route_attempt{&net};
    RouteHistoryScope history(&net, "repairNetRouteGaps");
    RepairPhaseTimer timer(net, binding_index, "exact_gap_search");
    const std::function<bool()> cancelled =
        cancel ? std::function<bool()>(
                     [&]
                     {
                         const bool stop = cancel();
                         timer.cancelled |= stop;
                         return stop;
                     })
               : std::function<bool()>{};

    if (binding_index >= net.routes.size())
        return false;
    const auto &binding = net.routes[binding_index];
    auto *route = routeBindingStorage(net.routes[binding_index]);
    if (!route)
        return false;
    const auto reroute_from_source = [&]
    {
        if (cancelled && cancelled())
            return false;
        const bool complete =
            groundFromSiblingLanding(net, binding_index, *route) ||
            repairFromSource(net, binding_index, cancelled, max_states, max_hops,
                             grounding_preemption, nullptr, nullptr, false, false,
                             1, nullptr, false, false, incoming_sources, nullptr, false, nullptr, reverse_index);
        if (complete)
            timer.success = true;
        return complete;
    };

    RouteOwnerQueries owner_queries;
    while (hasRouteGaps(*route))
    {
        if (cancelled && cancelled())
            return false;
        const auto gap_at =
            std::find_if(route->begin(), route->end(), [](const auto &w)
                         { return w.type == Wire::WIRE_GAP; });
        const Wire gap = *gap_at;
        Tile *start = Device::current().getTile(gap.from.x, gap.from.y);
        Tile *finish = Device::current().getTile(gap.to.x, gap.to.y);
        const bool debug_repair =
            std::getenv("SCALEPNR_DEBUG_ROUTE_REPAIR") != nullptr;
        if (debug_repair)
            std::fprintf(stderr,
                         "REPAIR net=%s gap=(%d,%d)/DST%d->(%d,%d)/DST%d\n",
                         net.name.c_str(), gap.from.x, gap.from.y,
                         gap.from_node, gap.to.x, gap.to.y, gap.to_node);
        if (!start || !finish || gap.from_node < 0 || gap.to_node < 0)
            return false;
        const int distance = std::max(std::abs(gap.to.x - gap.from.x),
                                      std::abs(gap.to.y - gap.from.y));
        if (auto *trace = RouteSearchTrace::current)
            trace->stream()
                << "REPAIR_SEARCH distance=" << distance
                << " mode=" << (distance <= GROUNDING_RADIUS ? "full" : "angle")
                << '\n';
        const bool terminal_tail = gap.to_node_type == CB_NODE_LOCAL;
        const NodeMask reserved_terminal_joints =
            terminal_tail ? packedInputJointReservations(*finish, binding.to,
                                                         binding.to_port)
                          : NodeMask{};
        // The only boundary exemptions are the retained start and destination.
        auto same_source = [&](const rtl::NetRouteBinding &other)
        {
            return rtl::sameRouteSource(binding.from, binding.from_port,
                                        other.from, other.from_port);
        };

        const bool new_start = !start->cb.dst_busy.jump.testBit(gap.from_node);
        // The preceding Tile keeps the physical departure. A new owner
        // can claim its former landing before this binding is repaired.
        const bool open_start = gap_at != route->begin() &&
            std::prev(gap_at)->landing_unrouted &&
            std::prev(gap_at)->to == gap.from &&
            routeLandingDst(*std::prev(gap_at)) == gap.from_node;
        if (new_start && !open_start)
            return false;

        for (const auto &[tile, type, node] :
             {std::tuple{start, CB_NODE_DST, gap.from_node},
              std::tuple{finish, terminal_tail ? CB_NODE_LOCAL : CB_NODE_DST,
                         gap.to_node}})
        {
            if (new_start && tile == start && type == CB_NODE_DST &&
                node == gap.from_node)
                continue;
            auto owners = findNetOwnersByNode(*tile, type, node);
            const bool valid =
                !owners.empty() &&
                std::all_of(owners.begin(), owners.end(),
                            [&](const auto &r)
                            {
                                return r.net &&
                                       r.binding_index < r.net->routes.size() &&
                                       same_source(
                                           r.net->routes[r.binding_index]);
                            });
            // A selected repair records the exact early gate, not just a
            // generic failure.
            if (timer.enabled)
                std::fprintf(stderr,
                             "REPAIR_BOUNDARY call=%llu tile=(%d,%d) type=%d "
                             "node=%d owners=%zu result=%s\n",
                             static_cast<unsigned long long>(timer.id),
                             tile->coord.x, tile->coord.y,
                             static_cast<int>(type), node, owners.size(),
                             valid            ? "accepted"
                             : owners.empty() ? "missing_owner"
                                              : "foreign_or_invalid_owner");
            if (!valid)
            {
                // The fixed departure cannot reach this gap through a
                // foreign arrival. Search from an earlier routed visit.
                if (open_start && tile == start && type == CB_NODE_DST &&
                    node == gap.from_node)
                    return reroute_from_source();
                return false;
            }

        }

        // A free-only gap search cannot enter a terminal whose every incoming
        // DST belongs to another signal. Keep free, retained and sibling
        // entries; only a proven foreign cut lets us go straight to the
        // existing fallback.
        bool foreign_terminal_cut = false;
        if (terminal_tail && finish->cb_type)
        {
            finish->cb_type->ensureDerivedMasks();
            const auto entries =
                finish->cb_type->dsts_reaching_local.get(gap.to_node).jump;
            if (entries != NodeMask{} &&
                (entries & ~finish->cb.dst_busy.jump) == NodeMask{})
            {
                foreign_terminal_cut = !entries.for_each_set_bit(
                    [&](int dst)
                    {
                        const auto owners =
                            findNetOwnersByNode(*finish, CB_NODE_DST, dst);
                        return owners.empty() ||
                               std::any_of(
                                   owners.begin(), owners.end(),
                                   [&](const auto &owner)
                                   {
                                       return !owner.net ||
                                              owner.binding_index >=
                                                  owner.net->routes.size() ||
                                              same_source(
                                                  owner.net->routes
                                                      [owner.binding_index]);
                                   });
                    });
            }

        }

        // A retained DST can also have a proven foreign cut on every incoming
        // SRC. Unknown owners, same-signal arcs and free alternatives forbid
        // this shortcut.
        if (!terminal_tail && incoming_sources &&
            !(start == finish && gap.from_node == gap.to_node))
        {
            bool any = false, blocked = true;
            incoming_sources(
                finish->coord, CB_NODE_DST, gap.to_node,
                [&](Coord at, CBNodeNameType kind, int node)
                {
                    any = true;
                    auto *tile = Device::current().getTile(at.x, at.y);
                    if (kind != CB_NODE_SRC || !tile || node < 0 ||
                        !tile->cb.src_busy.jump.testBit(node))
                    {
                        blocked = false;
                        return;
                    }

                    const auto owners = findNetOwnersByNode(*tile, kind, node);
                    if (owners.empty() ||
                        std::any_of(
                            owners.begin(), owners.end(),
                            [&](const auto &owner)
                            {
                                return !owner.net ||
                                       owner.binding_index >=
                                           owner.net->routes.size() ||
                                       same_source(
                                           owner.net
                                               ->routes[owner.binding_index]);
                            }))
                        blocked = false;
                });
            foreign_terminal_cut = any && blocked;
        }

        if (foreign_terminal_cut)
            traceRepairDecision(
                "gap_terminal",
                repairNode(gap.from, CB_NODE_DST, gap.from_node),
                repairNode(gap.to, gap.to_node_type, gap.to_node),
                "all_entries_foreign_owned");


        GapSearch search{.gap = gap,
                         .finish = *finish,
                         .binding = binding,
                         .timer = timer,
                         .owner_queries = owner_queries,
                         .cancelled = cancelled,
                         .reserved_terminal_joints = reserved_terminal_joints,
                         .terminal_tail = terminal_tail,
                         .new_start = new_start,
                         .debug_repair = debug_repair,
                         .label_limit = max_states,
                         .steps = {{start, gap.from_node, -1, 0, {}}},
                         .path_departures = {{{gap.from.x, gap.from.y, gap.from_node}, 0}}};
        timer.add(RepairCounter::gap_labels);
        if (!foreign_terminal_cut)
            next(search, 0);

        if (search.reached < 0)
        {
            // Inspect the failed frontier before fallback can mutate any
            // leases. This selected, bounded dump is diagnostic only; it never
            // prunes search.
            const char *failure_filter =
                std::getenv("SCALEPNR_DEBUG_GAP_FAILURE_NET");
            if (failure_filter && *failure_filter &&
                (net.name.find(failure_filter) != std::string::npos ||
                 binding.route_name.find(failure_filter) != std::string::npos))
            {
                std::cout << "GAP_FAILURE_FRONTIER net="
                          << std::quoted(net.name)
                          << " route=" << std::quoted(binding.route_name)
                          << " states=" << search.steps.size()
                          << " shown=" << std::min<size_t>(16, search.steps.size())
                          << " target=(" << gap.to.x << ',' << gap.to.y << ")/"
                          << int(gap.to_node_type) << ':' << gap.to_node
                          << '\n';
                auto mask = [&](const char *name, const NodeMask &bits)
                {
                    std::cout << ' ' << name << "=[";
                    bits.for_each_set_bit(
                        [&](int bit)
                        {
                            std::cout << bit << ',';
                            return false;
                        });
                    std::cout << ']';
                };

                auto node = [&](Tile &tile, CBNodeNameType kind, int id)
                {
                    const auto *name = tile.cb_type
                                           ? tile.cb_type->nodeName(kind, id)
                                           : nullptr;
                    std::cout
                        << "GAP_FAILURE_NODE tile=(" << tile.coord.x << ','
                        << tile.coord.y << ") type=" << int(kind)
                        << " node=" << id << " name="
                        << std::quoted(name ? std::string(*name)
                                            : std::string{})
                        << " leased=" << repairNodeLeased(tile.cb, kind, id);
                    const auto owners = findNetOwnersByNode(tile, kind, id);
                    std::cout << " owners=" << owners.size() << '\n';
                    for (const auto &owner : owners)
                    {
                        if (!owner.net ||
                            owner.binding_index >= owner.net->routes.size())
                            continue;
                        const auto &other =
                            owner.net->routes[owner.binding_index];
                        std::cout << "GAP_FAILURE_OWNER net="
                                  << std::quoted(owner.net->name)
                                  << " route=" << std::quoted(other.route_name)
                                  << " route_id=" << other.route_id
                                  << " same_source=" << same_source(other)
                                  << '\n';
                    }

                };

                for (size_t i = 0; i < std::min<size_t>(16, search.steps.size()); ++i)
                {
                    const auto &step = search.steps[i];
                    auto &tile = *step.tile;
                    std::cout << "GAP_FAILURE_STATE index=" << i
                              << " parent=" << step.parent
                              << " depth=" << step.depth
                              << " via_src=" << step.edge.jump;
                    mask("src_busy", tile.cb.src_busy.jump);
                    mask("dst_busy", tile.cb.dst_busy.jump);
                    mask("joint_busy", tile.cb.joint_busy.jump);
                    std::cout << '\n';
                    node(tile, CB_NODE_DST, step.dst);
                    if (!tile.cb_type)
                        continue;
                    const auto *sources = pnr::FullSearch::srcNodes(
                        *(tile.cb_type), CB_NODE_DST, step.dst);
                    if (!sources)
                        continue;
                    for (int src : *sources)
                    {
                        node(tile, CB_NODE_SRC, src);
                        const auto targets =
                            Device::current().resolveJumpTargets(tile, src);
                        std::cout << "GAP_FAILURE_TARGETS src=" << src
                                  << " count=" << targets.size() << '\n';
                        for (const auto &target : targets)
                            if (target.tile && target.dst_node >= 0)
                                node(*target.tile, CB_NODE_DST,
                                     target.dst_node);
                    }

                }

            }

            timer.next("source_fallback");
            // One selected-call summary distinguishes an empty frontier from a
            // cap.
            if (timer.enabled)
                std::fprintf(
                    stderr,
                    "REPAIR_OUTCOME call=%llu result=gap_unreached labels=%zu "
                    "max_states=%zu max_hops=%d foreign_terminal_cut=%d\n",
                    static_cast<unsigned long long>(timer.id), search.steps.size(),
                    max_states, max_hops, foreign_terminal_cut);
            if (debug_repair)
                std::fprintf(stderr, "REPAIR failed states=%zu limit=%zu\n",
                             search.steps.size(), max_states);
            // A source restart can also reach LOCAL bridges outside the
            // nearby retained-boundary search.
            if (reroute_from_source())
                return true;

            if (const char *filter =
                    std::getenv("SCALEPNR_AUDIT_SOURCE_REACHABILITY");
                filter && *filter && net.name.find(filter) != std::string::npos)
            {
                const char *path =
                    std::getenv("SCALEPNR_SOURCE_REACHABILITY_LOG");
                std::ofstream out(path && *path ? path
                                                : "source_reachability.log",
                                  std::ios::app);
                if (!out)
                    throw std::runtime_error(
                        "cannot open source reachability audit log");
                if (!auditNetRouteReachability(net, binding_index, out))
                    auditNetRouteReachability(net, binding_index, out, false);
            }

            // Opt-in, read-only evidence at the actual repair frontier. The
            // normal task failure location may instead fall back to the
            // retained sink pin.
            if (audit_failure)
            {
                std::unordered_set<Tile *> audited;
                auto audit = [&](Tile *tile)
                {
                    if (tile && audited.insert(tile).second)
                        audit_failure(*tile);
                };

                audit(start);
                audit(finish);
                // Bound diagnostic output when an unrelated failure exhausts a
                // large search. Include every reached Tile for the
                // small-frontier case.
                for (size_t i = 0; i < std::min<size_t>(search.steps.size(), 16); ++i)
                {
                    const auto &step = search.steps[i];
                    audit(step.tile);
                    if (!step.tile->cb_type)
                        continue;
                    const auto *sources = pnr::FullSearch::srcNodes(
                        *(step.tile->cb_type), CB_NODE_DST, step.dst);
                    if (!sources)
                        continue;
                    for (int src : *sources)
                    {
                        if (step.tile->cb.src_busy.jump.testBit(src))
                            continue;
                        for (const auto &target :
                             Device::current().resolveJumpTargets(*step.tile,
                                                                  src))
                            audit(target.tile);
                    }

                }

            }

            return false;
        }

        timer.next("exact_gap_commit");
        std::vector<Wire> replacement;
        search.buildBridge(replacement);
        if (replacement.empty())
            return false;

        // Discover replicas through the retained boundary, including aliases in
        // other RTL nets. Construct all new vectors before committing any
        // lease.

        std::vector<GapEdit> edits;
        std::unordered_set<rtl::Net *> nets{&net};
        for (auto &ref : start->routedNets)
            if (ref.peer)
                nets.insert(ref.peer);
        for (auto *other_net : nets)
            for (auto &other : other_net->routes)
            {
                if (!same_source(other))
                    continue;
                auto *wires = routeBindingStorage(other);
                if (!wires ||
                    std::any_of(edits.begin(), edits.end(), [&](const auto &e)
                                { return e.route == wires; }))
                    continue;
                auto found = std::find_if(
                    wires->begin(), wires->end(),
                    [&](const auto &w)
                    {
                        return w.type == Wire::WIRE_GAP &&
                               sameCoord(w.from, gap.from) &&
                               sameCoord(w.to, gap.to) &&
                               w.from_node == gap.from_node &&
                               w.to_node_type == gap.to_node_type &&
                               w.to_node == gap.to_node;
                    });
                if (found == wires->end())
                    continue;
                std::vector<Wire> next(wires->begin(), found);
                if (!next.empty() && routeLandingDst(next.back()) == gap.from_node &&
                    next.back().to == gap.from)
                {
                    next.back().landing_unrouted = false;
                    if (new_start && replacement.front().type == Wire::WIRE_ROUTE_EDGE &&
                        next.back().type == Wire::WIRE_CROSSBAR)
                        next.back().owns_landing = true;
                }
                for (auto w : replacement)
                {
                    // A donor or another repaired replica can have a different
                    // prefix (including an equivalent numeric-edge
                    // representation). Common-prefix promotion cannot protect
                    // these later hops when that route is removed. Every
                    // repaired segment therefore keeps independent lease
                    // claims.
                    w.shared = false;
                    if (!next.empty() && next.back().type == Wire::WIRE_CROSSBAR &&
                        next.back().owns_landing && w.type == Wire::WIRE_ROUTE_EDGE &&
                        w.from_node_type == CB_NODE_DST && w.from == next.back().to &&
                        w.from_node == next.back().dst)
                        w.owns_from = false;
                    next.push_back(std::move(w));
                }

                next.insert(next.end(), found + 1, wires->end());
                edits.push_back({other_net, wires, std::move(next)});
            }

        if (edits.empty() || (cancelled && cancelled()))
            return false;
        for (const auto &w : replacement)
        {
            auto *tile = Device::current().getTile(w.from.x, w.from.y);
            if (w.type == Wire::WIRE_ROUTE_EDGE)
            {
                if (w.owns_from)
                    tile->cb.dst_busy.jump.setBit(w.from_node);
                if (w.to_node_type == CB_NODE_LOCAL)
                    tile->cb.local_busy.local.setBit(w.to_node);
                else if (w.to_node_type == CB_NODE_SRC)
                    tile->cb.src_busy.jump.setBit(w.to_node);
                continue;
            }
            if (w.jump >= 0)
                tile->cb.src_busy.jump.setBit(w.jump);
            if (w.owns_landing)
                Device::current().getTile(w.to.x, w.to.y)->cb.dst_busy.jump.setBit(w.dst);
            if (w.owns_dst)
                tile->cb.dst_busy.jump.setBit(w.local);
            if (w.joint >= 0)
                tile->cb.joint_busy.jump.setBit(w.joint);
            if (w.joint2 >= 0)
                tile->cb.joint_busy.jump.setBit(w.joint2);
        }

        for (auto &edit : edits)
            edit.route->swap(edit.next);
        std::unordered_map<rtl::Net *, std::vector<std::vector<Wire>>> affected;
        for (auto &edit : edits)
            affected[edit.net].push_back(std::move(edit.next));
        for (const auto &[n, old] : affected)
            refreshNetRouteTiles(*n, old);
        timer.next("exact_gap_search");
    }

    timer.success = true;
    return true;
}

// Assemble the selected physical jumps, followed by Grounding for an input endpoint.
// Used by run() and traceFromPrefixLanding() after the recursive search succeeds.
// Each parent stores its own jump and must be followed to recover the route in order.
void RouteRepair::GapSearch::buildBridge(std::vector<Wire> &bridge) const
{
    const auto typed = [](Coord from, CBNodeNameType from_type, int from_node,
                          Coord to, CBNodeNameType to_type, int to_node)
    {
        Wire wire;
        wire.type = Wire::WIRE_ROUTE_EDGE;
        wire.from = from;
        wire.to = to;
        wire.from_node_type = from_type;
        wire.from_node = from_node;
        wire.to_node_type = to_type;
        wire.to_node = to_node;
        return wire;
    };
    for (int i = reached; steps[i].parent >= 0; i = steps[i].parent)
    {
        const auto &step = steps[i];
        auto edge = step.edge;
        if (step.local_relay < 0)
        {
            if (!bridge.empty() && bridge.back().type == Wire::WIRE_ROUTE_EDGE)
            {
                edge.owns_landing = true;
                bridge.back().owns_from = false;
            }
            bridge.push_back(edge);
            continue;
        }

        auto landing = typed(edge.from, CB_NODE_SRC, edge.jump, edge.to, CB_NODE_DST, edge.dst);
        // The following transit or retained fragment owns the landing.
        landing.owns_dst = false;
        bridge.push_back(landing);
        bridge.push_back(typed(edge.from, CB_NODE_LOCAL, step.local_relay,
                                    edge.from, CB_NODE_SRC, edge.jump));
        auto entry = typed(edge.from, CB_NODE_DST, edge.local,
                           edge.from, CB_NODE_LOCAL, step.local_relay);
        entry.owns_from = edge.owns_dst;
        bridge.push_back(entry);
    }
    std::reverse(bridge.begin(), bridge.end());
    if (terminal_tail)
        bridge.push_back(grounding);
}

// Angle-trace from a prefix landing to the retained entry or the mapped input LOCAL.
// Used by repairFromRetainedFork() for a free bridge to the retained island or input.
bool RouteRepair::traceFromPrefixLanding(Tile &start, int dst, Tile &target, CBNodeNameType kind,
                                          int node, const NodeMask &reserved, size_t &budget,
                                          std::vector<Wire> &bridge)
{
    if (!budget || (cancel && cancel()))
        return false;
    Wire gap;
    gap.type = Wire::WIRE_GAP;
    gap.from = start.coord;
    gap.from_node_type = CB_NODE_DST;
    gap.from_node = dst;
    gap.to = target.coord;
    gap.to_node_type = kind;
    gap.to_node = node;
    RepairPhaseTimer timer(net, binding_index, "exact_gap_search");
    RouteOwnerQueries owners;
    GapSearch search{.gap = gap, .finish = target, .binding = net.routes[binding_index],
                     .timer = timer, .owner_queries = owners, .cancelled = cancel,
                     .reserved_terminal_joints = reserved, .terminal_tail = kind == CB_NODE_LOCAL,
                     .new_start = false, .debug_repair = false, .label_limit = budget,
                     .angle_from_fork = true, .steps = {{&start, dst, -1, 0, {}}},
                     .path_departures = {{{start.coord.x, start.coord.y, dst}, 0}}};
    timer.add(RepairCounter::gap_labels);
    next(search, 0);
    budget -= search.steps.size();
    if (search.reached < 0)
        return false;
    search.buildBridge(bridge);
    timer.success = !bridge.empty();
    return timer.success;
}

// Trace from the retained DST to the landing where the forward path entered its repair window.
// Used by next() for a nearby GAP or the first in-range landing of an angle-guided approach.
void RouteRepair::traceNearbyGapBackward(GapSearch &search, size_t anchor_index)
{
    const auto anchor = search.steps[anchor_index];
    auto &start = *anchor.tile;
    // Each reverse expansion spends one label from the existing GAP allowance.
    // Reserve the rest for forward search, including same-source shared wires.
    const size_t forward_reserve = max_states - max_states / 4;
    const auto stopped = [&]
    {
        return search.reached >= 0 || search.label_limit <= forward_reserve ||
               search.steps.size() >= search.label_limit || pnr::InputRepairBudget::stopped() ||
               (search.cancelled && search.cancelled());
    };
    if (stopped())
        return;
    // A sibling can already carry the signal out of a congested start. Keep views
    // of those connected hops so the reverse search can meet them at a leased DST.
    absl::flat_hash_map<std::tuple<int, int, int>, std::span<const Wire>> shared_prefixes;
    if (start.cb.dst_busy.jump.testBit(anchor.dst))
    {
        visitRepairTileBindings(start, [&](rtl::Net &candidate, size_t index)
        {
            if (index >= candidate.routes.size())
                return;
            auto &other = candidate.routes[index];
            if (!rtl::sameRouteSource(search.binding.from, search.binding.from_port,
                                      other.from, other.from_port))
                return;
            const auto *route = routeBindingStorage(other);
            if (!route || !isRouteComplete(*route))
                return;
            size_t first = route->size();
            for (size_t i = 0; i < route->size(); ++i)
            {
                const auto &wire = (*route)[i];
                if (wire.type != Wire::WIRE_CROSSBAR || wire.jump < 0 || wire.pos == 0 ||
                    wire.landing_unrouted || wire.dst < 0)
                {
                    first = route->size();
                    continue;
                }
                if (wire.from == start.coord && wire.local == anchor.dst)
                    first = i;
                else if (first < i && ((*route)[i - 1].to != wire.from || (*route)[i - 1].dst != wire.local))
                    first = route->size();
                if (first > i || i - first >= static_cast<size_t>(max_hops))
                    continue;
                const auto prefix = std::span(*route).subspan(first, i - first + 1);
                const auto key = std::tuple{wire.to.x, wire.to.y, wire.dst};
                auto [known, added] = shared_prefixes.try_emplace(key, prefix);
                if (!added && prefix.size() < known->second.size())
                    known->second = prefix;
            }
        });
    }
    const auto join_prefix = [&](auto &&self, std::span<const Wire> prefix, const GapHop *suffix) -> void
    {
        if (prefix.empty())
        {
            next(search, anchor_index, suffix, true);
            return;
        }
        const auto &wire = prefix.back();
        auto *landing = Device::current().getTile(wire.to.x, wire.to.y);
        if (landing)
        {
            auto *from = Device::current().getTile(wire.from.x, wire.from.y);
            const bool shared_start = prefix.size() == 1 && from == &start;
            const pnr::RouteTileVisit entrance{from == landing || shared_start ? nullptr : from};
            if (!entrance.accepted)
                return;
            const GapHop hop{wire.jump, *landing, wire.dst, suffix};
            self(self, prefix.first(prefix.size() - 1), &hop);
        }
    };
    absl::flat_hash_map<std::pair<Tile *, int>, int> explored_depth;
    const auto visit = [&](auto &&self, Tile &landing, int dst, int hops_left,
                           const GapHop *suffix) -> void
    {
        if (stopped())
            return;
        if (&landing == &start && dst == anchor.dst)
        {
            // Recheck every physical jump, including repeated-Tile resource usage,
            // through the forward repair's lease and ancestry checks.
            next(search, anchor_index, suffix, true);
            return;
        }
        const pnr::RouteTileVisit entrance{suffix && &suffix->landing == &landing ? nullptr : &landing};
        if (!entrance.accepted)
            return;
        if (!hops_left)
            return;
        auto [entry, inserted] = explored_depth.try_emplace({&landing, dst}, hops_left);
        if (!inserted && entry->second >= hops_left)
            return;
        entry->second = hops_left;
        if (!pnr::InputRepairBudget::expand())
            return;
        --search.label_limit;
        pnr::countRouteSearchExpansion(pnr::RouteSearchEngine::repair_full);
        search.timer.expand(repairNode(landing.coord, CB_NODE_DST, dst));
        incoming_sources(landing.coord, CB_NODE_DST, dst,
            [&](Coord at, CBNodeNameType kind, int src)
            {
                if (stopped() || kind != CB_NODE_SRC)
                    return;
                auto *tile = Device::current().getTile(at.x, at.y);
                if (!tile || !tile->cb_type || tile->cb.src_busy.jump.testBit(src) ||
                    (tile->cb.src_deadend.jump.testBit(src) && &landing != &search.finish))
                    return;
                tile->cb_type->ensureDerivedMasks();
                NodeMask entries = tile->cb_type->dsts_reaching_src.get(src).jump;
                NodeMask free = entries & ~tile->cb.dst_busy.jump;
                if (tile == &start && entries.testBit(anchor.dst))
                    free.setBit(anchor.dst);
                const GapHop hop{src, landing, dst, suffix};
                if (!shared_prefixes.empty())
                {
                    const NodeMask leased = entries & tile->cb.dst_busy.jump;
                    leased.for_each_set_bit([&](int previous)
                    {
                        const auto known = shared_prefixes.find({at.x, at.y, previous});
                        int joint2 = -1;
                        if (known != shared_prefixes.end() &&
                            pnr::selectJointToSrc(*tile, CB_NODE_DST, previous, src, &joint2, true) != -2)
                        {
                            const pnr::RouteTileVisit entrance{tile == &landing ? nullptr : tile};
                            if (!entrance.accepted)
                                return false;
                            join_prefix(join_prefix, known->second, &hop);
                            if (search.reached >= 0 && search.timer.enabled)
                                std::fprintf(stderr, "REPAIR_SHARED_JOIN call=%llu tile=(%d,%d) dst=%d shared_hops=%zu hops=%d\n",
                                             static_cast<unsigned long long>(search.timer.id), at.x, at.y, previous,
                                             known->second.size(), search.steps[search.reached].depth);
                        }
                        return stopped();
                    });
                }
                free.for_each_set_bit([&](int previous)
                {
                    int joint2 = -1;
                    if (pnr::selectJointToSrc(*tile, CB_NODE_DST, previous, src, &joint2, true) != -2)
                        self(self, *tile, previous, hops_left - 1, &hop);
                    return stopped();
                });
                if (stopped())
                    return;
                const auto &type = *tile->cb_type;
                for (const auto &[local, exits] : type.local_src.values)
                {
                    if (!exits.jump.testBit(src) || tile->cb.local_busy.local.testBit(local) ||
                        tile->isPinNodeLeased(local) || pnr::inputLocalReserved(*tile, local))
                        continue;
                    NodeMask relay_dsts = type.dsts_reaching_local.get(local).jump &
                                          ~tile->cb.dst_busy.jump;
                    if (tile == &start)
                        relay_dsts.setBit(anchor.dst);
                    const GapHop relay{src, landing, dst, suffix, local};
                    relay_dsts.for_each_set_bit([&](int previous)
                    {
                        if (type.dst_local.get(previous).local.testBit(local))
                            self(self, *tile, previous, hops_left - 1, &relay);
                        return stopped();
                    });
                    if (stopped())
                        return;
                }
            });
    };
    const int hop_limit = std::min(max_hops - anchor.depth, pnr::dockingHopLimit(GROUNDING_RADIUS));
    for (int hops = 1; hops <= hop_limit && !stopped(); ++hops)
        visit(visit, search.finish, search.gap.to_node, hops, nullptr);
}

// Search from the current repair DST to the retained boundary using active path claims in its Tile.
// Called by RouteRepair::next(), RouteRepair::run() and RouteRepair::traceNearbyGapBackward().
bool RouteRepair::next(GapSearch &search, size_t label_index, const GapHop *hop,
                       bool replaying)
{
    auto &timer = search.timer;
    const auto &cancelled = search.cancelled;
    const auto &gap = search.gap;
    auto *finish = &search.finish;
    const auto &binding = search.binding;
    const auto &reserved_terminal_joints = search.reserved_terminal_joints;
    const bool terminal_tail = search.terminal_tail;
    const bool new_start = search.new_start;
    const bool debug_repair = search.debug_repair;
    if (cancelled && cancelled())
        return false;

    const GapStep step = search.steps[label_index];
    const bool crossed_tile = step.parent < 0 || search.steps[step.parent].tile != step.tile;
    const pnr::RouteTileVisit entrance{crossed_tile && !replaying ? step.tile : nullptr};
    if (!entrance.accepted)
        return false;
    const auto trace_from =
        repairNode(step.tile->coord, CB_NODE_DST, step.dst);
    if (!pnr::InputRepairBudget::expand())
        return false;

    const bool local_search = !search.angle_from_fork && withinRepairFullSearch(step.tile->coord, gap.to);
    pnr::countRouteSearchExpansion(local_search ? pnr::RouteSearchEngine::repair_full
                                                : pnr::RouteSearchEngine::repair_fast);
    timer.expand(trace_from);
    traceRepairDecision(
        "gap_pop", trace_from,
        repairNode(gap.to, gap.to_node_type, gap.to_node), "expand");
    if (debug_repair)
        std::fprintf(stderr, "REPAIR expand=(%d,%d)/DST%d depth=%d\n",
                     step.tile->coord.x, step.tile->coord.y, step.dst,
                     step.depth);
    if (!terminal_tail && step.tile == finish &&
        step.dst == gap.to_node)
    {
        search.reached = label_index;
        return true;
    }

    if (!step.tile->cb_type)
        return false;
    // Check a reached boundary before the label ceiling. Grounding at
    // the current terminal Tile needs no additional inter-tile label.
    if (search.steps.size() >= search.label_limit &&
        (!terminal_tail || step.tile != finish))
        return false;

    auto &type = *step.tile->cb_type;
    type.ensureDerivedMasks();
    // Only departures from this Tile can use its SRCs and JOINTs.
    // A return through a different DST can use its remaining resources.
    const auto [x, y] = step.tile->coord;
    NodeMask occupied = step.tile->cb.joint_busy.jump, path_sources;
    const int local_relay = hop ? hop->local_relay : -1;
    bool relay_on_path = false;
    for (auto visit = search.path_departures.lower_bound({x, y, -1});
         visit != search.path_departures.end() &&
         std::get<0>(visit->first) == x && std::get<1>(visit->first) == y;
         ++visit)
    {
        timer.add(RepairCounter::gap_tile_path_steps);
        if (visit->second == 0)
            continue;
        const auto &previous = search.steps[visit->second];
        const auto &w = previous.edge;
        relay_on_path |= local_relay >= 0 && local_relay == previous.local_relay;
        if (w.jump >= 0)
            path_sources.setBit(w.jump);
        if (w.joint >= 0)
            occupied.setBit(w.joint);
        if (w.joint2 >= 0)
            occupied.setBit(w.joint2);
    }

    if (terminal_tail && step.tile == finish)
    {
        const auto path = pnr::localSearch(type, pnr::LocalSearchDirection::input,
            gap.to_node, step.dst, occupied | reserved_terminal_joints);
        if (path)
        {
            search.grounding.from = search.grounding.to = finish->coord;
            search.grounding.pos = 1;
            search.grounding.local = step.dst;
            search.grounding.joint = path->joint;
            search.grounding.joint2 = path->joint2;
            search.grounding.owns_dst = new_start || label_index != 0;
            search.reached = label_index;
            return true;
        }

    }

    // A marked incoming jump permits only completion in this Tile.
    if (step.parent >= 0 && step.edge.jump >= 0)
    {
        const auto *previous = Device::current().getTile(
            step.edge.from.x, step.edge.from.y);
        if (previous &&
            previous->cb.src_deadend.jump.testBit(step.edge.jump))
            return false;
    }

    if (step.depth >= max_hops || search.steps.size() >= search.label_limit)
        return false;

    if (!hop && local_search && !terminal_tail && incoming_sources &&
        (step.parent < 0 || !withinRepairFullSearch(search.steps[step.parent].tile->coord, gap.to)))
    {
        traceNearbyGapBackward(search, label_index);
        if (search.reached >= 0)
            return true;
    }

    const auto *full_sources =
        local_search
            ? pnr::FullSearch::srcNodes(type, CB_NODE_DST, step.dst)
            : nullptr;
    NodeMask connected;
    if (!local_search)
    {
        // The angle cursor ranks the exits reachable from this DST.
        // Direct, one-JOINT, and two-JOINT paths use the same masks
        // as the lease check below.
        connected = type.dst_src.get(step.dst).jump;
        type.dst_joint.get(step.dst).joint.for_each_set_bit(
            [&](int first)
            {
                connected |= type.joint_reachable_srcs.get(first).jump;
                type.joint_joint.get(first).joint.for_each_set_bit(
                    [&](int second)
                    {
                        connected |=
                            type.joint_reachable_srcs.get(second).jump;
                        return false;
                    });
                return false;
            });
    }

    // Descendant steps keep this entry alive while recording their own departures.
    auto &departure = search.path_departures.at({x, y, step.dst});
    // Both modes share the lease checks and recursive hop below.
    bool route_found = false;
    const auto try_exit = [&](int src)
    {
        if (search.steps.size() >= search.label_limit || (cancelled && cancelled()))
            return true;

        timer.add(RepairCounter::gap_edges);
        const auto trace_src =
            repairNode(step.tile->coord, CB_NODE_SRC, src);
        auto reject = [&](std::string_view reason)
        {
            traceRepairDecision("gap_exit", trace_from, trace_src,
                                reason);
        };

        if (pnr::TraceRouteForward::isDeadend(*step.tile, src, gap.to))
        {
            reject("persistent_src_deadend");
            return false;
        }

        if (debug_repair)
            std::fprintf(stderr, "REPAIR src=%d busy=%d\n", src,
                         step.tile->cb.src_busy.jump.testBit(src));
        // A prior repair may already have restored a common portion of
        // this tree. Reuse only that exact same-source DST->SRC->DST
        // fragment, never a foreign lease or another incoming
        // connection to this SRC.
        const SharedRepairEdge *shared_edge = nullptr;
        SharedRepairEdge owned_edge;
        if (step.tile->cb.src_busy.jump.testBit(src))
        {
            // The retained fork already supplies the shared segment. New bridge jumps need free leases.
            if (search.angle_from_fork)
                return false;
            timer.add(RepairCounter::shared_edge_checks);
            if (search.shared_tile != step.tile || search.shared_dst != step.dst)
            {
                collectSharedRepairEdges(*step.tile, step.dst, binding,
                                         search.shared_sources, search.shared_edges);
                search.shared_tile = step.tile;
                search.shared_dst = step.dst;
            }

            if (search.shared_sources.testBit(src))
            {
                owned_edge = search.shared_edges[src];
                shared_edge = &owned_edge;
            }

            if (!shared_edge)
            {
                timer.add(RepairCounter::gap_busy_src);
                reject("busy_src_no_shared_edge");
                return false;
            }

            if (debug_repair)
                std::fprintf(
                    stderr, "REPAIR verify_shared_src=(%d,%d)/%d\n",
                    step.tile->coord.x, step.tile->coord.y, src);
            timer.add(RepairCounter::owner_checks);
            const bool same_tree = search.owner_queries.allMatch(
                *step.tile, CB_NODE_SRC, src,
                [&](const auto &ref)
                {
                    const auto &other = ref.net->routes[ref.binding_index];
                    return rtl::sameRouteSource(binding.from, binding.from_port,
                                                other.from, other.from_port);
                });
            if (!same_tree)
            {
                timer.add(RepairCounter::gap_busy_src);
                reject("foreign_src_owner");
                return false;
            }

        }

        // Select an actually free direct/one-joint/two-joint
        // connection.
        if (path_sources.testBit(src))
        {
            reject("prefix_src");
            return false;
        }

        int joint = -1, joint2 = -1;
        if (local_relay >= 0)
        {
            if (shared_edge || relay_on_path ||
                step.tile->cb.local_busy.local.testBit(local_relay) ||
                step.tile->isPinNodeLeased(local_relay) ||
                pnr::inputLocalReserved(*step.tile, local_relay) ||
                !type.dst_local.get(step.dst).local.testBit(local_relay) ||
                !type.local_src.get(local_relay).jump.testBit(src))
            {
                reject("local_relay_blocked");
                return false;
            }
            traceRepairDecision("gap_relay", trace_from,
                                repairNode(step.tile->coord, CB_NODE_LOCAL, local_relay), "eligible");
        }
        else if (shared_edge)
        {
            joint = shared_edge->joint;
            joint2 = shared_edge->joint2;
        }

        else if (!type.dst_src[step.dst].jump.testBit(src))
        {
            const NodeMask first =
                type.dst_joint[step.dst].joint & ~occupied;
            const NodeMask last =
                type.src_reachable_joints[src].joint & ~occupied;
            joint = (first & last).firstSetBit();
            if (joint < 0)
                first.for_each_set_bit(
                    [&](int node)
                    {
                        joint = (type.joint_joint[node].joint & last)
                                    .firstSetBit();
                        if (joint < 0)
                            return false;
                        joint2 = node;
                        return true;
                    });
            if (joint < 0)
            {
                reject("joint_blocked");
                return false;
            }

        }

        reject("exit_eligible");
        Device::JumpTargetCursor landings;
        TileJumpTarget target;
        while (Device::current().nextJumpTarget(*step.tile, src, landings, target))
        {
            if (debug_repair && target.tile)
                std::fprintf(stderr,
                             "REPAIR target=(%d,%d)/DST%d busy=%d\n",
                             target.tile->coord.x, target.tile->coord.y,
                             target.dst_node,
                             target.dst_node >= 0 &&
                                 target.tile->cb.dst_busy.jump.testBit(
                                     target.dst_node));
            if (!target.tile || target.dst_node < 0 ||
                (step.tile->cb.src_deadend.jump.testBit(src) &&
                 target.tile != finish))
                continue;
            if (hop && (target.tile != &hop->landing || target.dst_node != hop->dst))
                continue;
            if (shared_edge &&
                (!sameCoord(shared_edge->to, target.tile->coord) ||
                 shared_edge->dst != target.dst_node))
                continue;
            const bool terminal = !terminal_tail &&
                                  target.tile == finish &&
                                  target.dst_node == gap.to_node;
            const auto trace_dst = repairNode(
                target.tile->coord, CB_NODE_DST, target.dst_node);
            if (!terminal && !shared_edge &&
                target.tile->cb.dst_busy.jump.testBit(target.dst_node))
            {
                timer.add(RepairCounter::gap_busy_dst);
                traceRepairDecision("gap_jump", trace_src, trace_dst,
                                    "busy_dst");
                continue;
            }

            if (search.steps.size() >= search.label_limit)
            {
                timer.add(RepairCounter::gap_limit);
                traceRepairDecision("gap_jump", trace_src, trace_dst,
                                    "state_limit");
                continue;
            }

            const auto key =
                std::tuple{target.tile->coord.x, target.tile->coord.y,
                           target.dst_node};
            const auto [landing, inserted] = search.path_departures.try_emplace(key, 0);
            if (!inserted)
            {
                timer.add(RepairCounter::gap_seen);
                traceRepairDecision("gap_jump", trace_src, trace_dst,
                                    "prefix_dst");
                continue;
            }

            Wire w;
            w.from = step.tile->coord;
            w.to = target.tile->coord;
            w.pos = 1;
            w.local = step.dst;
            w.jump = src;
            w.dst = target.dst_node;
            w.route_jump = target.jump_node;
            w.joint = joint;
            w.joint2 = joint2;
            w.shared = shared_edge != nullptr;
            w.owns_dst = new_start || label_index != 0;
            if (const auto *name = type.nodeName(CB_NODE_DST, step.dst))
                w.from_wire_name = *name;
            if (const auto *name = type.nodeName(CB_NODE_SRC, src))
                w.src_wire_name = *name;
            w.dst_wire_name = target.dst_wire;
            search.steps.push_back({target.tile, target.dst_node,
                                    static_cast<int>(label_index), step.depth + 1, w, local_relay});
            departure = search.steps.size() - 1;
            timer.add(RepairCounter::gap_labels);
            traceRepairDecision("gap_jump", trace_src, trace_dst,
                                "descend");
            route_found = next(search, departure, hop ? hop->suffix : nullptr, replaying);
            departure = 0;
            search.path_departures.erase(landing);
            if (route_found)
                return true;
        }

        return false;
    };

    if (hop)
    {
        try_exit(hop->src);
        return route_found;
    }

    if (local_search)
    {
        if (full_sources)
            pnr::fullSearch(0, full_sources->size(), [&](size_t index)
            {
                return try_exit((*full_sources)[index]);
            });
        return route_found;
    }

    pnr::FastSearchCursor fast_cursor;
    const auto angle = gap.to - step.tile->coord;
    for (int src; (src = pnr::fastSearch(type, angle, fast_cursor, connected)) >= 0;)
        if (try_exit(src))
            break;
    return route_found;
}


namespace pnr
{
namespace
{
constexpr int ROUTE_POS_SOURCE = 0;
}

// Format a route node identifier using its physical name or typed numeric fallback.
// Called by appendRouteFragmentNodes(), routeOwnedLeaseNodes() and routeSharedLeaseNodes().
static std::string routeNodeId(const Coord &coord, const std::string &wire_name,
                        const char *fallback_type, int fallback_node)
{
    if (!wire_name.empty())
    {
        return std::format("({},{})/{}", coord.x, coord.y, wire_name);
    }

    return std::format("({},{})/{}{}", coord.x, coord.y, fallback_type,
                       fallback_node);
}

// Append the ordered diagnostic node identifiers represented by a route fragment.
// Called by routeTreeNodes().
static void appendRouteFragmentNodes(std::vector<std::string> &nodes,
                              const Wire &fragment)
{
    auto push_unique = [&](std::string node)
    {
        if (node.empty())
        {
            return;
        }

        if (nodes.empty() || nodes.back() != node)
        {
            nodes.push_back(std::move(node));
        }

    };

    if (fragment.type == Wire::WIRE_TILE_PIN)
    {
        push_unique(routeNodeId(fragment.from, fragment.src_wire_name, "L",
                                fragment.local));
        return;
    }

    if (fragment.type != Wire::WIRE_CROSSBAR)
    {
        return;
    }

    push_unique(routeNodeId(fragment.from, fragment.from_wire_name,
                            fragment.pos == ROUTE_POS_SOURCE ? "L" : "D",
                            fragment.local));
    push_unique(
        routeNodeId(fragment.from, fragment.src_wire_name, "S", fragment.jump));
    push_unique(routeNodeId(fragment.to, fragment.dst_wire_name, "D",
                            fragment.dst >= 0 ? fragment.dst : fragment.local));
}

// Numeric route nodes used by the scheduler's routing diagnostics.
// Called by RouteDesign::routeTaskBatch(), RouteDesign::unrouteSourceTree() and logMalformedRouteTrees().
// Node order comes from the sequence of route fragments.
std::vector<std::string> routeTreeNodes(const std::vector<Wire> &route)
{
    std::vector<std::string> nodes;

    for (const Wire &fragment : route)
    {
        appendRouteFragmentNodes(nodes, fragment);
    }

    return nodes;
}

} // namespace pnr

#ifdef SCALEPNR_ROUTE_DESIGN_REPAIR
#include "RouteDesign.h"

namespace pnr
{
// Enumerate node identifiers for leases owned by this route.
// Called by RouteDesign::checkSharedRoutePrefixOwners().
static std::vector<std::string> routeOwnedLeaseNodes(const std::vector<Wire> &route)
{
    std::vector<std::string> nodes;
    auto append = [&](const Coord &coord, const char *type, int node)
    {
        if (node >= 0)
        {
            nodes.push_back(routeNodeId(coord, {}, type, node));
        }

    };

    for (size_t index = 0; index < route.size(); ++index)
    {
        const Wire &fragment = route[index];
        if (fragment.shared)
        {
            continue;
        }

        if (fragment.type == Wire::WIRE_TILE_PIN)
        {
            if (index + 1 == route.size())
            {
                append(fragment.from, "L", fragment.local);
            }

            continue;
        }

        if (fragment.type != Wire::WIRE_CROSSBAR)
        {
            continue;
        }

        append(fragment.from, "S", fragment.jump);
        append(fragment.from, "J", fragment.joint);
        append(fragment.from, "J", fragment.joint2);
        if (fragment.pos == ROUTE_POS_SOURCE)
        {
            append(fragment.from, "L", fragment.local);
        }

        else if (fragment.owns_dst)
        {
            append(fragment.from, "D", fragment.local);
        }

    }

    return nodes;
}

// Enumerate node identifiers for shared leases referenced by this route.
// Called by RouteDesign::checkSharedRoutePrefixOwners().
// Each shared fragment contributes the node identities it leases at its coordinates.
static std::vector<std::string> routeSharedLeaseNodes(const std::vector<Wire> &route)
{
    std::vector<std::string> nodes;
    auto append = [&](const Coord &coord, const char *type, int node)
    {
        if (node >= 0)
        {
            nodes.push_back(routeNodeId(coord, {}, type, node));
        }

    };

    for (const Wire &fragment : route)
    {
        if (!fragment.shared)
        {
            continue;
        }

        if (fragment.type != Wire::WIRE_CROSSBAR)
        {
            continue;
        }

        append(fragment.from, "S", fragment.jump);
        append(fragment.from, "J", fragment.joint);
        append(fragment.from, "J", fragment.joint2);
        if (fragment.pos == ROUTE_POS_SOURCE)
        {
            append(fragment.from, "L", fragment.local);
        }

        else
        {
            // A shared replica does not own this destination, but another route
            // in the same physical source tree must own it.
            append(fragment.from, "D", fragment.local);
        }

    }

    return nodes;
}

namespace
{
constexpr size_t FULL_NAME_LIMIT = std::numeric_limits<size_t>::max();
}

// Check shared-prefix owners and report conflicted source trees.
// Called by RouteDesign::routeDesign(), with calls in repair_prefixes.cpp.
void RouteDesign::checkSharedRoutePrefixOwners(rtl::Design &design)
{
    std::unordered_map<std::string, std::unordered_set<std::string>>
        owned_nodes_by_source;
    std::unordered_map<std::string, std::unordered_set<std::string>>
        sources_by_owned_node;
    std::unordered_map<std::string, std::string> source_labels;
    std::unordered_set<std::string> protected_sources;
    std::unordered_set<std::string> stale_sources;
    for (auto &module : design.modules)
    {
        for (auto &net : module.nets)
        {
            for (rtl::NetRouteBinding &binding : net.routes)
            {
                std::vector<Wire> *route = fpga::routeBindingStorage(binding);
                // An incomplete route can still own a valid source prefix while
                // Moving reroutes its suffix; include that owner for sibling
                // checks.
                if (!route || route->empty() || !binding.from)
                {
                    continue;
                }

                std::string source_key =
                    sourceRouteKey(binding.from, binding.from_port);
                if (!net.routeCanBePreempted())
                {
                    protected_sources.insert(source_key);
                }

                // Route names remain stable even when tests intentionally
                // rebuild endpoint storage.
                source_labels[source_key] =
                    binding.route_name + " (" + binding.from_port + ")";
                auto &owned = owned_nodes_by_source[source_key];
                for (const std::string &node : routeOwnedLeaseNodes(*route))
                {
                    owned.insert(node);
                    sources_by_owned_node[node].insert(source_key);
                }

            }

        }

    }

    // Recover ownership metadata damaged inside one physical source tree. A
    // shared prefix may become its owner's only survivor after branch edits; it
    // can take ownership only when no different source owns any prefix lease.
    for (auto &module : design.modules)
    {
        for (auto &net : module.nets)
        {
            if (!net.routeCanBePreempted())
            {
                continue;
            }

            for (rtl::NetRouteBinding &binding : net.routes)
            {
                std::vector<Wire> *route = fpga::routeBindingStorage(binding);
                if (!routeHasSharedFragments(route) || !binding.from)
                {
                    continue;
                }

                const std::string source_key =
                    sourceRouteKey(binding.from, binding.from_port);
                std::vector<std::string> prefix_nodes =
                    routeSharedLeaseNodes(*route);
                auto owned_it = owned_nodes_by_source.find(source_key);
                bool missing_owner = false;
                bool foreign_owner = false;
                for (const std::string &node : prefix_nodes)
                {
                    if (owned_it == owned_nodes_by_source.end() ||
                        !owned_it->second.contains(node))
                    {
                        missing_owner = true;
                    }

                    auto source_it = sources_by_owned_node.find(node);
                    if (source_it != sources_by_owned_node.end())
                    {
                        for (const std::string &owner_source :
                             source_it->second)
                        {
                            foreign_owner |= owner_source != source_key;
                        }

                    }

                }

                if (!missing_owner || foreign_owner)
                {
                    continue;
                }

                for (Wire &fragment : *route)
                {
                    if (!fragment.shared)
                    {
                        continue;
                    }

                    fragment.shared = false;
                    if (fragment.type == Wire::WIRE_CROSSBAR &&
                        fragment.pos != ROUTE_POS_SOURCE)
                    {
                        fragment.owns_dst = true;
                    }

                }

                auto &owned = owned_nodes_by_source[source_key];
                for (const std::string &node : routeOwnedLeaseNodes(*route))
                {
                    owned.insert(node);
                    sources_by_owned_node[node].insert(source_key);
                }

            }

        }

    }

    // A physical route node cannot be privately owned by independent source
    // trees. Report this as inconsistent ownership.
    size_t ownership_conflicts = 0;
    for (const auto &[node, sources] : sources_by_owned_node)
    {
        if (sources.size() < 2)
        {
            continue;
        }

        for (const std::string &source : sources)
        {
            if (!protected_sources.contains(source))
            {
                stale_sources.insert(source);
            }

        }

        if (++ownership_conflicts <= 32)
        {
            std::ostringstream source_list;
            bool first = true;
            for (const std::string &source : sources)
            {
                auto label = source_labels.find(source);
                source_list
                    << (first ? "" : ", ")
                    << (label == source_labels.end() ? source : label->second);
                first = false;
            }

            PNR_LOG1("ROUT",
                     "routeDesign cross-source ownership conflict: node='{}', "
                     "sources=[{}]",
                     node, source_list.str());
        }

    }

    for (auto &module : design.modules)
    {
        for (auto &net : module.nets)
        {
            if (!net.routeCanBePreempted())
            {
                continue;
            }

            for (size_t binding_index = 0; binding_index < net.routes.size();
                 ++binding_index)
            {
                rtl::NetRouteBinding &binding = net.routes[binding_index];
                std::vector<Wire> *route = fpga::routeBindingStorage(binding);
                if (!route || route->empty() ||
                    !routeHasSharedFragments(route) ||
                    !fpga::isRouteComplete(*route) || !binding.from ||
                    !binding.to)
                {
                    continue;
                }

                std::vector<std::string> prefix_nodes =
                    routeSharedLeaseNodes(*route);
                if (prefix_nodes.empty())
                {
                    continue;
                }

                std::string source_key =
                    sourceRouteKey(binding.from, binding.from_port);
                auto owned_it = owned_nodes_by_source.find(source_key);
                std::string missing_node;
                for (const std::string &node : prefix_nodes)
                {
                    if (owned_it == owned_nodes_by_source.end() ||
                        !owned_it->second.contains(node))
                    {
                        missing_node = node;
                        break;
                    }

                }

                if (missing_node.empty())
                {
                    continue;
                }

                stale_sources.insert(source_key);
                if (stale_sources.size() <= 32)
                {
                    PNR_LOG1("ROUT",
                             "routeDesign shared-prefix ownership conflict: net='{}', "
                             "route_name='{}', binding={}, missing='{}', "
                             "source='{}'",
                             net.makeName(FULL_NAME_LIMIT), binding.route_name,
                             binding_index, missing_node, source_key);
                }

            }

        }

    }

    if (!stale_sources.empty())
        failRouting(nullptr, "inconsistent shared route ownership");
}

// Repair a binding and synchronously finish any eligible endpoint cuts.
// Used in 6.2_finish_source_restart_preemption.cpp, fanout_complete_input.cpp, fanout_gap_replay.cpp and route_region_replay.cpp.
bool RouteDesign::repairTaskGaps(RouteTask &task, size_t binding_index,
                                 size_t max_states, bool source_probe,
                                 bool allow_complete_victim)
{
    BlockingRouteRepair repair(*this, task, moving_stage || moving_trunks_stage);
    return repair.finish(repairTaskGapsImpl(
        task, binding_index, max_states, source_probe,
        allow_complete_victim));
}

// Find the JOINTs in the binding's final Grounding that can accept a new incoming arc.
// Called by repairFromRetainedFork().
// Each compact or typed wire records its own arc and each JOINT can have other live consumers.
static NodeMask privateGroundingJoints(rtl::Net &net, size_t binding, std::span<const Wire> route, Tile &tile)
{
    NodeMask joints;
    size_t begin = route.size() - 1;
    int kind = CB_NODE_LOCAL, node = route.back().local;
    while (begin)
    {
        const auto &wire = route[begin - 1];
        if (wire.shared || wire.from != tile.coord || wire.to != tile.coord)
            break;
        if (wire.type == Wire::WIRE_CROSSBAR && wire.jump < 0 && begin + 1 == route.size())
        {
            if (wire.joint >= 0) joints.setBit(wire.joint);
            if (wire.joint2 >= 0) joints.setBit(wire.joint2);
            --begin;
            break;
        }
        if (wire.type != Wire::WIRE_ROUTE_EDGE || !wire.owns_dst ||
            wire.to_node_type != kind || wire.to_node != node)
            break;
        if (kind == CB_NODE_JOINT) joints.setBit(node);
        --begin;
        kind = wire.from_node_type;
        node = wire.from_node;
        if (kind != CB_NODE_JOINT)
            break;
    }
    NodeMask reusable;
    (joints & tile.cb.joint_busy.jump).for_each_set_bit([&](int joint)
    {
        if (!routeUsesNode(route.first(begin), tile, CB_NODE_JOINT, joint, false, false) &&
            repairBoundaryIsUnshared(net, binding, tile, CB_NODE_JOINT, joint))
            reusable.setBit(joint);
        return false;
    });
    return reusable;
}

// Install the bridge to the retained island or input and claim the prefix landing if the cut freed it.
// Used by repairFromRetainedFork() and repairThroughContinuedTakeoff() to install the proved path.
static bool installRetainedFork(RouteDesign &router, const RouteDesign::RouteTask &branch,
                                size_t binding_index, std::vector<Wire> &route, size_t end,
                                size_t resume, std::vector<Wire> &bridge, const NodeMask &private_joints,
                                bool occupied, bool allow_complete_victim, size_t departure_index = 0)
{
    const Wire pin = route.back();
    if (bridge.empty() || router.routeStageSearchCancelled())
        return false;
    const bool joins_island = resume < route.size();
    if (joins_island)
    {
        const auto &gap = route[resume - 1];
        if (bridge.back().to != gap.to || routeLandingDst(bridge.back()) != gap.to_node)
            return false;
    }
    else if (bridge.back().type != Wire::WIRE_TILE_PIN || bridge.back().local != pin.local ||
             bridge.back().from != pin.from)
        return false;
    auto &first = bridge.front();
    const auto &arrival = route[end - 1];
    const int dst = routeLandingDst(arrival);
    if (first.from != arrival.to)
        return false;
    if (first.type == Wire::WIRE_CROSSBAR && first.local == dst)
    {
        first.pos = arrival.landing_unrouted ? route_detail::ROUTE_POS_TRANSIT
                                            : route_detail::ROUTE_POS_FORK;
        first.owns_dst = arrival.landing_unrouted;
    }
    else if (!occupied && first.type == Wire::WIRE_ROUTE_EDGE &&
             first.from_node_type == CB_NODE_DST && first.from_node == dst)
        first.owns_from = arrival.landing_unrouted;
    else
        return false;
    std::vector<RouteCutNode> available;
    const auto cut_takeoff = [&](std::vector<RouteCutNode> *preview)
    {
        return RouteDesign::preemptTakeoff(&router, bridge[departure_index], branch, allow_complete_victim,
                                           preview, false, false, bridge);
    };
    if (occupied && !cut_takeoff(&available))
        return false;
    if (!joins_island)
    {
        bridge.back() = pin;
        available.push_back({pin.from, CB_NODE_LOCAL, pin.local});
        private_joints.for_each_set_bit([&](int joint)
        {
            if (routeUsesNode(bridge, *Device::current().getTile(pin.from.x, pin.from.y),
                              CB_NODE_JOINT, joint, false, false))
                available.push_back({pin.from, CB_NODE_JOINT, joint});
            return false;
        });
    }
    if (!commitPreparedRouteWithPreemption(bridge, available, [&]
        { return !occupied || cut_takeoff(nullptr); }))
        return false;
    preserveSurvivingSourcePrefix(*branch.net, binding_index, nullptr, end, resume);
    // The first discarded transit fragment may have owned the fork DST.
    if (first.type == Wire::WIRE_CROSSBAR)
        first.owns_dst = true;
    else
        first.owns_from = true;
    std::vector<std::vector<Wire>> removed(1);
    removed.front().assign(std::make_move_iterator(route.begin() + end),
                           std::make_move_iterator(route.begin() + resume));
    const Coord fork = arrival.to;
    route[end - 1].landing_unrouted = false;
    auto position = route.erase(route.begin() + end, route.begin() + resume);
    route.insert(position, std::make_move_iterator(bridge.begin()), std::make_move_iterator(bridge.end()));
    registerNetRouteTiles(*branch.net, route, binding_index);
    releaseRouteLeases(removed.front());
    refreshNetRouteTiles(*branch.net, removed);
    PNR_LOG1("ROUT", "Repair grounded from retained fork: net='{}' tile=({},{}) dst={} takeoff_cut={} retained_island={} intra_tile_continuations={}",
             branch.net_name, fork.x, fork.y, dst, occupied, joins_island, departure_index);
    return true;
}

// Prove an occupied branch departure reached through free continuations inside its own Crossbar.
// Called by repairFromRetainedFork().
static bool repairThroughContinuedTakeoff(RouteDesign &router, const RouteDesign::RouteTask &branch,
                                         size_t binding, std::vector<Wire> &route, size_t end, Tile &fork,
                                         Tile &sink, int pin, const NodeMask &reserved,
                                         const NodeMask &private_joints, bool allow_complete_victim, size_t &budget)
{
    struct Continuation
    {
        Wire wire;
        const Continuation *previous;
    };
    const auto append = [](const auto &self, const Continuation &link, std::vector<Wire> &path) -> void
    {
        if (link.previous)
            self(self, *link.previous, path);
        path.push_back(link.wire);
    };
    const int root = routeLandingDst(route[end - 1]);
    const NodeMask unavailable = reserved | (sink.cb.joint_busy.jump & ~private_joints);
    NodeMask visited;
    visited.setBit(root);
    const auto search = [&](const auto &self, int node, const Continuation *prefix) -> bool
    {
        return RouteDesign::visitTakeoffJumps(router, fork, node, CB_NODE_DST, sink.coord,
            [&](const Wire &jump, Tile &landing)
        {
            if (!budget || !InputRepairBudget::expand())
                return false;
            --budget;
            countRouteSearchExpansion(RouteSearchEngine::docking_forward);
            if (fork.cb.src_deadend.jump.testBit(jump.jump))
                return false;
            Wire edge = jump;
            edge.pos = prefix ? route_detail::ROUTE_POS_TRANSIT : route_detail::ROUTE_POS_FORK;
            edge.owns_dst = prefix != nullptr;
            if (&landing == &fork)
            {
                if (visited.testBit(edge.dst) || fork.cb.dst_busy.jump.testBit(edge.dst) ||
                    fork.cb.src_busy.jump.testBit(edge.jump) || fork.cb.joint_busy.jump.testBit(edge.joint) ||
                    fork.cb.joint_busy.jump.testBit(edge.joint2))
                    return false;
                visited.setBit(edge.dst);
                const Continuation local{edge, prefix};
                const bool success = self(self, edge.dst, &local);
                visited.clearBit(edge.dst);
                return success;
            }
            if (!prefix || &landing != &sink ||
                (!fork.cb.src_busy.jump.testBit(edge.jump) && !sink.cb.dst_busy.jump.testBit(edge.dst) &&
                 !fork.cb.joint_busy.jump.testBit(edge.joint) && !fork.cb.joint_busy.jump.testBit(edge.joint2)))
                return false;
            return localSearch(*sink.cb_type, LocalSearchDirection::input, pin, edge.dst, unavailable,
                [&](LocalPath path)
            {
                std::vector<Wire> bridge;
                append(append, *prefix, bridge);
                const size_t departure = bridge.size();
                bridge.push_back(edge);
                Wire terminal;
                terminal.from = terminal.to = sink.coord;
                terminal.local = edge.dst;
                terminal.joint = path.joint;
                terminal.joint2 = path.joint2;
                terminal.pos = route_detail::ROUTE_POS_TRANSIT;
                bridge.push_back(terminal);
                bridge.push_back(route.back());
                return installRetainedFork(router, branch, binding, route, end, route.size(), bridge,
                                           private_joints, true, allow_complete_victim, departure);
            });
        });
    };
    return search(search, root, nullptr);
}

// Check that every binding on the retained DST enters through a GAP from the same driver.
// Called by repairFromRetainedFork() before connecting a new physical arrival.
// The individual bindings distinguish a disconnected island from a DST with a live incoming wire.
static bool canDriveRetainedIsland(const RouteDesign::RouteTask &task, size_t binding_index,
                                   Tile &tile, int dst)
{
    bool open = true;
    visitRepairTileBindings(tile, [&](rtl::Net &net, size_t index)
    {
        if (!open || index >= net.routes.size() || (&net == task.net && index == binding_index))
            return;
        auto &binding = net.routes[index];
        const auto *route = routeBindingStorage(binding);
        if (!route)
            return;
        bool starts_at_gap = false, uses_entry = false;
        for (const Wire &wire : *route)
        {
            if (wire.to == tile.coord)
            {
                if (!wire.landing_unrouted &&
                    ((wire.type == Wire::WIRE_CROSSBAR && wire.jump >= 0 && wire.dst == dst) ||
                     (wire.type == Wire::WIRE_ROUTE_EDGE && wire.to_node_type == CB_NODE_DST && wire.to_node == dst)))
                {
                    open = false;
                    return;
                }
                starts_at_gap |= wire.type == Wire::WIRE_GAP && wire.to_node_type == CB_NODE_DST && wire.to_node == dst;
            }
            if (wire.from == tile.coord)
                uses_entry |= (wire.type == Wire::WIRE_CROSSBAR && wire.pos != 0 && wire.local == dst) ||
                              (wire.type == Wire::WIRE_ROUTE_EDGE && wire.from_node_type == CB_NODE_DST && wire.from_node == dst);
        }
        open = !uses_entry || (starts_at_gap &&
            rtl::sameRouteSource(task.from, task.from_port, binding.from, binding.from_port));
    });
    return open;
}
// Reconnect a retained landing to the island or input using the shared state allowance.
// Used by repairTaskGapsImpl() for free and occupied endpoint repair.
static bool repairFromRetainedFork(RouteDesign &router, const RouteDesign::RouteTask &task,
                                   size_t binding_index, std::vector<Wire> &route,
                                   fpga::RouteRepair &repair, BackwardResolveIndex &index,
                                   bool allow_cut, bool allow_complete_victim,
                                   size_t &budget, size_t resume)
{
    if (route.size() < 3 || route.front().type != Wire::WIRE_TILE_PIN ||
        route.back().type != Wire::WIRE_TILE_PIN || (resume == route.size() && route.back().shared))
        return false;
    const auto gap = std::ranges::find(route, Wire::WIRE_GAP, &Wire::type);
    if (gap == route.end())
        return false;
    const Wire pin = route.back();
    auto &device = Device::current();
    const bool joins_island = resume < route.size();
    const auto kind = joins_island ? CB_NODE_DST : CB_NODE_LOCAL;
    const auto &boundary = joins_island ? route[resume - 1] : pin;
    const Coord target_coord = joins_island ? boundary.to : pin.from;
    const int node = joins_island ? boundary.to_node : pin.local;
    auto *target = device.getTile(target_coord.x, target_coord.y);
    if (!target || !target->cb_type || node < 0 ||
        !(joins_island ? canDriveRetainedIsland(task, binding_index, *target, node)
                       : repairBoundaryIsUnshared(*task.net, binding_index, *target, kind, node)))
        return false;
    if (joins_island)
    {
        const auto &next = route[resume];
        const bool owns_entry = next.type == Wire::WIRE_CROSSBAR
            ? next.pos != 0 && next.local == node && next.owns_dst
            : next.type == Wire::WIRE_ROUTE_EDGE && next.from_node_type == CB_NODE_DST &&
              next.from_node == node && next.owns_from;
        if (boundary.to_node_type != CB_NODE_DST || !owns_entry || next.shared ||
            next.from != target_coord || !target->cb.dst_busy.jump.testBit(node))
            return false;
    }
    else if (!target->isPinNodeLeased(node))
        return false;
    const auto reserved = joins_island ? NodeMask{} : packedInputJointReservations(*target, task.to, task.to_port);
    const auto private_joints = joins_island ? NodeMask{} : privateGroundingJoints(*task.net, binding_index, route, *target);
    RouteDesign::RouteTask branch{.from = task.from, .to = task.to, .net = task.net,
        .from_port = task.from_port, .to_port = task.to_port, .net_name = task.net_name, .fanout = true};
    const size_t gap_index = gap - route.begin();
    for (size_t end = gap_index; end > 1 && budget; --end)
    {
        if (router.routeStageSearchCancelled())
            return false;
        const auto &arrival = route[end - 1];
        const int dst = routeLandingDst(arrival);
        const bool in_docking_range = withinRepairFullSearch(arrival.to, target->coord);
        if (dst < 0 || (allow_cut && !in_docking_range))
            continue;
        auto *fork = device.getTile(arrival.to.x, arrival.to.y);
        if (!fork)
            continue;
        const bool open_landing = arrival.landing_unrouted;
        if (open_landing)
        {
            // A whole-Tile cut releases its incoming DST while the preceding physical departure survives.
            if (allow_cut || joins_island || end != gap_index ||
                arrival.to != gap->from || dst != gap->from_node || fork->cb.dst_busy.jump.testBit(dst))
                continue;
        }
        else if (!fork->cb.dst_busy.jump.testBit(dst) ||
                 !allNetOwnersMatch(*fork, CB_NODE_DST, dst, [&](const NetRouteRef &owner)
                 {
                     const auto &other = owner.net->routes[owner.binding_index];
                     return rtl::sameRouteSource(task.from, task.from_port, other.from, other.from_port);
                 }))
            continue;

        if (allow_cut && !joins_island && fork != target &&
            repairThroughContinuedTakeoff(router, branch, binding_index, route, end,
                *fork, *target, node, reserved, private_joints, allow_complete_victim, budget))
            return true;

        if (!allow_cut)
        {
            std::vector<Wire> bridge;
            if (repair.traceFromPrefixLanding(*fork, dst, *target, kind, node,
                                             reserved, budget, bridge))
            {
                if (!joins_island)
                    bridge.push_back(pin);
                if (installRetainedFork(router, branch, binding_index, route, end, resume,
                                        bridge, private_joints, false, allow_complete_victim))
                    return true;
            }

        }

        if (open_landing || !in_docking_range || !budget)
            continue;

        auto result = dockRetainedBoundary(*fork, dst, *target, kind, node, reserved,
                                          private_joints, index, allow_cut, budget);
        if (result.success && installRetainedFork(router, branch, binding_index, route, end, resume,
                                                  result.fragments, private_joints, false, allow_complete_victim))
            return true;
        for (auto &proof : result.blocked_bridges)
            if (allow_cut && proof.valid && proof.joins_frontiers && !proof.blocked_terminal &&
                proof.forward_prefix.empty() && proof.tile == fork->coord && proof.dst == dst &&
                installRetainedFork(router, branch, binding_index, route, end, resume,
                                    proof.backward_suffix, private_joints, true, allow_complete_victim))
                return true;
    }
    return false;
}

// Repair gaps and try retained landings and endpoint Takeoffs with one continuation allowance.
// Used by repairTaskGaps() and repairCutRoute().
bool RouteDesign::repairTaskGapsImpl(
    RouteTask &task, size_t binding_index, size_t max_states, bool source_probe,
    bool allow_complete_victim,
    bool blocking_cut)
{
    if (!task.net || binding_index >= task.net->routes.size())
        return false;
    auto *retained = fpga::routeBindingStorage(task.net->routes[binding_index]);
    if (!retained || retained->empty())
        return false;
    if (fpga::isRouteComplete(*retained))
    {
        task.search.clear();
        return true;
    }

    // Retained gaps enter through the ordinary Moving queue before relocation.
    // Focus this load for repair even if it can move, restoring the prior focus
    // before returning to the scheduler or ordinary fanout search.
    struct FocusScope
    {
        rtl::Inst *&value;
        rtl::Inst *saved;

        // Restore the enclosing repair focus on scope exit.
        // Called on scope exit in RouteDesign::repairTaskGapsImpl().
        ~FocusScope()
        {
            value = saved;
        }

    } scope{moving_focus_inst, moving_focus_inst};

    if (moving_stage && !moving_focus_inst)
    {
        rtl::Inst *target = movingPlacementTarget(task.to);
        if (target && target->tile.peer)
            moving_focus_inst = target;
    }

    // A sibling may already reach this exact physical input. A retained GAP
    // enters here before ordinary Fanout terminal reuse; do not rediscover that
    // complete route through a bounded fabric search. Look only at live input
    // owners, never use a disconnected downstream island as a source.
    if (retained && retained->size() >= 2 && fpga::hasRouteGaps(*retained) &&
        !routeStageSearchCancelled() &&
        retained->front().type == Wire::WIRE_TILE_PIN &&
        retained->back().type == Wire::WIRE_TILE_PIN)
    {
        const Wire &first = retained->front();
        const Wire &last = retained->back();
        Tile *tile = fpga::Device::current().getTile(last.from.x, last.from.y);
        FanoutBranchIndex completed_input;
        if (tile)
        {
            for (const auto &owner : fpga::findNetOwnersByNode(
                     *tile, fpga::CB_NODE_LOCAL, last.local))
            {
                if (!owner.net ||
                    owner.binding_index >= owner.net->routes.size())
                    continue;
                auto &b = owner.net->routes[owner.binding_index];
                const auto *base = fpga::routeBindingStorage(b);
                if (!rtl::sameRouteSource(b.from, b.from_port, task.from,
                                          task.from_port) ||
                    !base || !fpga::isRouteComplete(*base) ||
                    base->size() < 2 ||
                    base->front().type != Wire::WIRE_TILE_PIN ||
                    base->back().type != Wire::WIRE_TILE_PIN ||
                    !sameCoord(base->front().from, first.from) ||
                    base->front().local != first.local ||
                    !sameCoord(base->back().from, last.from) ||
                    base->back().local != last.local)
                    continue;
                completed_input.endpoints_by_tile[tile].push_back(
                    FanoutEndpointIndexEntry{b.owner, b.route_index,
                                             base->size() - 1});
            }

            if (!completed_input.endpoints_by_tile.empty() &&
                attachSharedDestinationLocalFanout(task, completed_input,
                                                   {tile}))
            {
                // Attachment publishes the complete replacement before
                // releasing its old private prefix, preserving every sibling's
                // ownership.
                fanout_branch_indexes.clear();
                route_changed = route_progress = true;
                task.search.clear();
                return true;
            }

        }

    }

    // Reusing a completed terminal needs no search. Moving forbids only the
    // broad gap/source searches below, not attachment to an already routed
    // input.
    if (!blocking_cut &&
        (moving_stage || moving_trunks_stage || !moving_input_cells.empty()))
        return false;
    std::function<void(Tile &)> audit_failure;
    if (RouteCongestionTrace::current)
    {
        audit_failure = [](Tile &tile)
        {
            RouteCongestionTrace::current->blocked(tile, "gap_repair_frontier",
                                                   {});
        };

    }

    fpga::RepairGroundingPreemption preemption;
    if (route_preemption_enabled)
        preemption = [&](Tile &tile, int local, const GroundingTerminalPath &entry,
                         bool commit, std::vector<fpga::RouteCutNode> &released)
        {
            return preemptGroundingTerminal(
                       tile, local, incomingDstMaskForRouteTile(tile),
                       fpga::packedInputJointReservations(tile, task.to, task.to_port),
                       task, entry, commit ? nullptr : &released,
                       allow_complete_victim).dst >= 0;
        };

    const bool repaired = [&]
    {
        BackwardResolveIndex index;
        fpga::RepairIncomingSources incoming;
        // The exact GAP and the retained SRC share one physical predecessor index.
        if (fpga && !source_probe)
        {
            index = backwardDockingIndex(
                retained->back().from,
                std::max(fpga->size_width, fpga->size_height));
            incoming = [&](Coord at, fpga::CBNodeNameType kind, int node,
                           const fpga::RepairIncomingSourceVisitor &visit)
            { visitBackwardPhysicalSources(index, at, kind, node, visit); };
        }

        // Prove blocked gap landings with the existing numeric reverse
        // topology; no free continuation is skipped merely because a preemption
        // is possible.
        const std::function<bool()> cancelled = [&] { return routeStageSearchCancelled(); };
        fpga::RouteRepair fork_repair(*task.net, binding_index, cancelled, max_states, 200,
                                     audit_failure, preemption, incoming);
        const bool complete = !source_probe
            ? fork_repair.run(incoming ? &index : nullptr)
            : fpga::completeNetRouteFromSource(
                *task.net, binding_index, cancelled, max_states, 200,
                preemption);
        if (complete)
            return true;
        if (cancelled() || retained->front().type != Wire::WIRE_TILE_PIN ||
            retained->back().type != Wire::WIRE_TILE_PIN)
            return false;

        size_t remaining_states = max_states;
        const auto repair_from_prefix = [&](bool allow_cut)
        {
            const auto last_gap = std::ranges::find(*retained | std::views::reverse, Wire::WIRE_GAP, &Wire::type);
            if (last_gap != retained->rend() && last_gap->to_node_type == CB_NODE_DST)
            {
                const size_t resume = last_gap.base() - retained->begin();
                if (resume < retained->size() &&
                    repairFromRetainedFork(*this, task, binding_index, *retained, fork_repair, index,
                                           allow_cut, allow_complete_victim, remaining_states, resume))
                    return true;
            }

            return repairFromRetainedFork(*this, task, binding_index, *retained, fork_repair, index,
                                          allow_cut, allow_complete_victim, remaining_states, retained->size());
        };
        if (incoming && repair_from_prefix(false))
            return true;
        if (!route_preemption_enabled || remaining_states < 3)
            return false;
        if (incoming && repair_from_prefix(true))
            return true;

        const Wire &output = retained->front();
        auto *departure = Device::current().getTile(output.from.x, output.from.y);
        if (!departure || remaining_states < 3)
            return false;
        const Coord sink = retained->back().from;
        return visitTakeoffJumps(*this, *departure, output.local, CB_NODE_LOCAL, sink,
            [&](const Wire &first, Tile &)
            {
                std::vector<fpga::RouteCutNode> released;
                if (remaining_states < 3 ||
                    TraceRouteForward::isDeadend(*departure, first.jump, sink) ||
                    !preemptTakeoff(this, first, task, allow_complete_victim, &released))
                    return false;
                const std::function<bool()> cut = [&]
                {
                    return preemptTakeoff(this, first, task, allow_complete_victim);
                };
                const fpga::RepairTakeoff takeoff{first, released, cut, remaining_states};
                return fpga::RouteRepair::repairFromSource(
                    *task.net, binding_index, cancelled, max_states, 200, {},
                    nullptr, nullptr, false, false, 1, nullptr, false, false,
                    {}, nullptr, false, &takeoff);
            });
    }();
    fanout_branch_indexes.clear();
    if (!repaired)
    {
        rememberRouteTaskFailure(task, retained);
        for (const auto &gap : *retained)
            if (gap.type == Wire::WIRE_GAP)
            {
                PNR_LOG1("ROUT",
                         "gap repair failed: net='{}' binding={} "
                         "boundary=({},{})/{}:{} -> ({},{})/{}:{} "
                         "deadline_expired={} watchdog_expired={}",
                         task.net_name, binding_index, gap.from.x, gap.from.y,
                         gap.from_node_type, gap.from_node, gap.to.x, gap.to.y,
                         gap.to_node_type, gap.to_node,
                         route_stage_deadline_expired,
                         route_stage_watchdog_expired);
                // Cancellation can return before the search-frontier
                // diagnostic. Keep both retained boundaries auditable even when
                // the stage clock expires.
                if (audit_failure)
                {
                    auto &device = Device::current();
                    if (auto *tile = device.getTile(gap.from.x, gap.from.y))
                        audit_failure(*tile);
                    if (gap.to.x != gap.from.x || gap.to.y != gap.from.y)
                        if (auto *tile = device.getTile(gap.to.x, gap.to.y))
                            audit_failure(*tile);
                }

                break;
            }

        return false;
    }

    route_changed = route_progress = true;
    if (fpga::isRouteComplete(*retained))
    {
        task.search.clear();
        return true;
    }

    return false;
}

// Reconnect one invalidated binding while the requesting route stays leased.
// Called by RouteDesign::BlockingRouteRepair::finish(), with calls in 6.2_finish_source_restart_preemption.cpp,
// 5.4_repair_deadline_identifies_cut_connection.cpp, and 6.3_repair_shared_input_from_fork.cpp.
bool RouteDesign::repairCutRoute(RouteTask &task, size_t binding_index,
                                 bool hard_failure)
{
    if (!task.net || !task.from || !task.to ||
        binding_index >= task.net->routes.size())
        return false;

    // Keep the requester live while repairing this binding. Any necessary
    // preemption belongs to this repair call and uses the same blocking order.
    BlockingRouteRepair repair(*this, task, hard_failure);
    struct RepairScope
    {
        RouteDesign &router;
        bool complete_only;
        int recursion_budget;

        // Restore the caller's route completeness mode and recursion budget.
        // Called on scope exit in RouteDesign::repairCutRoute().
        ~RepairScope()
        {
            router.complete_routes_only = complete_only;
            router.route_recursion_budget = recursion_budget;
        }

    } scope{*this, complete_routes_only, route_recursion_budget};

    complete_routes_only = true;
    route_recursion_budget = std::max(1, route_suffix_depth_limit);
    route_stats.exhausted_coord = {-1, -1};
    route_stats.has_last_busy = route_stats.has_last_no_src = false;
    task.endpoints_prepared = true;

    bool completed;
    const auto *retained = fpga::routeBindingStorage(task.net->routes[binding_index]);
    if (retained && fpga::hasRouteGaps(*retained))
    {
        // A retained GAP has its own search without a routeNetTask scope.
        route_detail::TaskCongestionDiagnostic diagnostic(*this, task, __func__);
        completed = repairTaskGapsImpl(task, binding_index,
                                      fpga::DEFAULT_ROUTE_REPAIR_STATES,
                                      false, true, true);
    }

    else
    {
        canonicalizeRouteTaskSource(task);
        if (!task.to->tile.peer ||
            (!task.net->distributed_source && (!task.from || !task.from->tile.peer)))
            return false;
        task.fanout = !task.net->distributed_source &&
                      sourceTreeHasCompleteExit(*task.from, task.from_port);
        completed = routeNetTask(task);
    }

    completed = completed && routeTaskIsComplete(task);
    if (!completed)
        rememberRouteTaskFailure(task,
            findBoundRoute(task.net, task.from, task.to, task.from_port,
                           task.to_port, task.net_name));
    return repair.finish(completed);
}

// Release the failed physical source tree and schedule one fresh attempt in this stage.
// Used by BlockingRouteRepair::finish() after a cut binding exhausts Repair.
// A next-stage handoff keeps each binding's own endpoints and fanout role.
bool RouteDesign::queueRepairRestart(const RouteTask &task, bool hard_failure)
{
    if (!task.net || !task.from || task.net->distributed_source)
        return false;
    if (routeStageSearchCancelled() &&
        (!InputRepairBudget::stopped() || route_stage_failed || route_stage_watchdog_expired ||
         (route_stage_deadline_enabled && std::chrono::steady_clock::now() >= route_stage_deadline)))
        return false;
    if (repairRestartQueued(task))
        return true;

    const auto key = sourceRouteKey(task.from, task.from_port);
    const bool restarted = repair_restarted_sources.contains(key);
    if (restarted && hard_failure)
    {
        failRouting(&task, "Repair restart already used in this stage");
        return false;
    }

    std::vector<RouteTask> routes;
    unrouteFailedRepair(*task.net, task.from, task.from_port, &routes);
    if (routes.empty())
        return false;

    route_progress = true;
    if (restarted)
    {
        const bool fanouts = fanout_stage || route_progress_stage == route_detail::FANOUT_STAGE_INDEX;
        auto &deferred = fanouts ? moving_destination_todo : moving_deferred_todo;
        failRouting(&task, fanouts ? "Repair restart already used; queued for Moving destinations"
                                  : "Repair restart already used; queued for Moving Trunks",
                    fpga::CB_NODE_LOCAL, -1, false, true);
        for (const auto &route : routes)
            appendUniqueRouteTask(deferred, route);
        return true;
    }

    repair_restarted_sources.insert(key);
    PNR_LOG("ROUT", "Repair exhausted: restarting source tree in stage='{}', net='{}', bindings={}",
            route_progress_stage_name, task.net_name, routes.size());
    repair_restart_todo.insert(repair_restart_todo.end(),
                               std::make_move_iterator(routes.begin()), std::make_move_iterator(routes.end()));
    route_progress_remaining_tasks += routes.size();
    return true;
}

} // namespace pnr
#endif
