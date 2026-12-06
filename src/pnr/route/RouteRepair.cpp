#include "RouteDump.h"
#include "RouteRepair.h"
#include <ranges>
#include "FastSearch.h"
#include "RouteDiagnostic.h"
#include "RouteHelpers.h"
#include "Device.h"
#include "Docking.h"
#include "LocalSearch.h"
#include "InputRepairBudget.h"
#include "RouteSource.h"
#include "RouteSearchBudget.h"
#include "RouteTileVisit.h"
#include "Tile.h"
#include "TraceRouteBackward.h"
#include "TraceRouteCommon.h"
#include "TraceRouteForward.h"
#include "Wire.h"
#include "on_return.h"

#include <absl/container/flat_hash_map.h>
#include <absl/container/flat_hash_set.h>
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
// Called by RouteRepair::searchFromDriver() and auditRouteReachability().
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
                tile->cb.local_busy.nodes.testBit(id) || tile->isPinNodeLeased(id);
            break;
        case CB_NODE_DST:
            l.busy = tile->cb.dst_busy.nodes.testBit(id);
            break;
        case CB_NODE_SRC:
            l.busy = tile->cb.src_busy.nodes.testBit(id);
            break;
        case CB_NODE_JOINT:
            l.busy = tile->cb.joint_busy.nodes.testBit(id);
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
            mask(cb.local_src[id].nodes, CB_NODE_SRC);
            mask(cb.local_joint[id].nodes, CB_NODE_JOINT);
            mask(cb.local_local[id].nodes, CB_NODE_LOCAL);
            for (const auto &t : device.resolveLocalTargets(*tile, id))
                if (t.tile)
                    add(node(t.tile->coord, t.node_type, t.node));
            break;
        case CB_NODE_DST:
            mask(cb.dst_src[id].nodes, CB_NODE_SRC);
            mask(cb.dst_joint[id].nodes, CB_NODE_JOINT);
            mask(cb.dst_local[id].nodes, CB_NODE_LOCAL);
            break;
        case CB_NODE_JOINT:
            mask(cb.joint_src[id].nodes, CB_NODE_SRC);
            mask(cb.joint_joint[id].nodes, CB_NODE_JOINT);
            mask(cb.joint_local[id].nodes, CB_NODE_LOCAL);
            break;
        case CB_NODE_SRC:
            mask(cb.src_joint[id].nodes, CB_NODE_JOINT);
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

        if (distance <= FULL_SEARCH_START_RADIUS)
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
// RouteRepair::RepairSuccessorSearch::visitOrderedSuccessors() and RouteRepair::searchFromDriver().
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
    if (pnr::CrossbarTraversal::visitSuccessors(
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
    if (!tile.cb.src_busy.nodes.testBit(src))
        return true;
    const auto exit = repairNode(tile.coord, CB_NODE_SRC, src);
    if (protected_nodes.contains(exit) || detached.contains(exit))
        return true;
    if (diagnostic)
        *diagnostic << "SOURCE_UNAVAILABLE_GOAL tile=" << tile.coord.x
                    << ',' << tile.coord.y << " src=" << src << '\n';
    return false;
}

static bool withinEndpointSearchStart(Coord from, Coord aim)
{
    return pnr::withinSearchWindow(from, aim, FULL_SEARCH_START_RADIUS);
}
// Test the handoff distance for a search approaching its destination.
// Called by the source repair ordering and GAP reverse joins.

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
        tile.cb_type->dst_src.get(id).nodes.testBit(retained_src))
        return retained_exit;

    NodeMask exits;
    if (kind == CB_NODE_DST)
        exits = tile.cb_type->dst_src.get(id).nodes & ~tile.cb.src_busy.nodes;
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
                landing.tile->cb.dst_busy.nodes.testBit(landing.dst_node) ||
                !landing.tile->cb_type->dst_src.get(landing.dst_node).nodes.testBit(retained_src))
                continue;
            return kind == CB_NODE_SRC ? repairNode(aim, CB_NODE_DST, landing.dst_node)
                                       : repairNode(tile.coord, CB_NODE_SRC, src);
        }

    }

    return std::nullopt;
}

// Stream candidates in terminal, angle, and physical fallback order.
// Called by RouteRepair::searchFromDriver().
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
    const bool nearby = repairing && withinEndpointSearchStart({x, y}, aim);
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
// Called by RouteRepair::enterGap(), RouteRepair::visitGapHop(), RouteRepair::searchFromDriver() and RouteRepair::run().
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
// Called by RouteRepair::searchFromDriver() and RouteRepair::run().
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
// RouteRepair::enterGap(), RouteRepair::visitGapHop(), RouteRepair::searchFromDriver() and RouteRepair::run().
void RouteRepair::RepairPhaseTimer::add(RepairCounter counter, uint64_t amount)
{
    if (enabled)
        stats.counters[unsigned(counter)] += amount;
}

// Record a search expansion and track which repair nodes were expanded.
// Called by RouteRepair::enterGap(), RouteRepair::joinGapBackward() and RouteRepair::searchFromDriver().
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
// Called by RouteRepair::searchFromDriver() and RouteRepair::run().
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
// Called on scope exit in RouteRepair::searchFromDriver() and RouteRepair::run().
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
// Called by RouteRepair::RepairSuccessorSearch::sourceAvailable(), RouteRepair::enterGap(),
// RouteRepair::joinGapBackward(), RouteRepair::searchFromDriver(), RouteRepair::visitGapHop() and RouteRepair::run().
RouteRepair::RepairNode RouteRepair::repairNode(Coord at, int type, int node)
{
    return {at.x, at.y, type, node};
}

// Extract the Tile coordinates from a repair-node key.
// Called by RouteRepair::RepairSuccessorSearch::localExits(),
// RouteRepair::RepairSuccessorSearch::sourceAvailable(),
// RouteRepair::RepairSuccessorSearch::visitOrderedSuccessors() and RouteRepair::searchFromDriver().
Coord RouteRepair::repairCoord(const RepairNode &node)
{
    return {std::get<0>(node), std::get<1>(node)};
}

// Numeric expansion needs one lease bit, not a copy of the 4096-bit mask.
// Called by RouteRepair::searchFromDriver() and RouteRepair::run().
bool RouteRepair::repairNodeLeased(const CBState &state, int kind, int id)
{
    switch (kind)
    {
    case CB_NODE_SRC:
        return state.src_busy.nodes.testBit(id);
    case CB_NODE_DST:
        return state.dst_busy.nodes.testBit(id);
    case CB_NODE_JOINT:
        return state.joint_busy.nodes.testBit(id);
    case CB_NODE_LOCAL:
        return state.local_busy.nodes.testBit(id);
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
        return state.src_busy.nodes;
    case CB_NODE_DST:
        return state.dst_busy.nodes;
    case CB_NODE_JOINT:
        return state.joint_busy.nodes;
    case CB_NODE_LOCAL:
        return state.local_busy.nodes;
    default:
        throw std::logic_error("invalid source trace node type");
    }

}

// Reserve a typed repair node for the current search branch.
// Called by RouteRepair::searchFromDriver().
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
// Called on scope exit in RouteRepair::searchFromDriver().
RouteRepair::RepairNodeLease::~RepairNodeLease()
{
    if (!was_leased)
        mask.clearBit(node);
    if (!reusable_node.empty())
        reusable_nodes->insert(std::move(reusable_node));
}

// Visit the live bindings passing through a Tile, including branches that borrow their incoming DST.
// Called by RouteRepair::collectSharedRepairEdges(), RouteRepair::joinGapBackward() and canDriveRetainedIsland().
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
// Called by RouteRepair::enterGap().
void RouteRepair::collectSharedRepairEdges(
    Tile &tile, int dst, const rtl::NetRouteBinding &source,
    SharedRepairEdges &edges)
{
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
                int kind = CB_NODE_DST, node = dst;
                for (size_t j = i; j < route->size(); ++j)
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
                    if (part.to_node_type == CB_NODE_JOINT || part.to_node_type == CB_NODE_LOCAL)
                        edge.bridges.push_back({static_cast<CBNodeNameType>(part.to_node_type), part.to_node});
                    else if (part.to_node_type != CB_NODE_SRC)
                        break;
                    kind = part.to_node_type;
                    node = part.to_node;
                }

            }

            if (edge.bridges.size() == 1)
            {
                const auto &relay = edge.bridges.front();
                if (relay.type == CB_NODE_LOCAL)
                    edge.local = relay.node;
                else
                    edge.joint = relay.node;
                edge.bridges.clear();
            }
            else if (edge.bridges.size() == 2 && edge.bridges[0].type == CB_NODE_JOINT &&
                     edge.bridges[1].type == CB_NODE_JOINT)
            {
                edge.joint2 = edge.bridges[0].node;
                edge.joint = edge.bridges[1].node;
                edge.bridges.clear();
            }

            if (src < 0 || src >= CB_MAX_NODES || edge.dst < 0 ||
                !routeUsesNode(*route, tile, CB_NODE_SRC, src, false, true))
                continue;
            const auto [first, last] = edges.equal_range(src);
            if (std::none_of(first, last, [&](const auto &entry)
                {
                    const auto &old = entry.second;
                    return sameCoord(old.to, edge.to) && old.dst == edge.dst &&
                           old.local == edge.local && old.joint == edge.joint && old.joint2 == edge.joint2 &&
                           old.bridges == edge.bridges;
                }))
                edges.emplace_hint(last, src, std::move(edge));
        }

    };

    visitRepairTileBindings(tile, inspect);
}
// Collect every proven landing of the current DST's shared departures into the frame.
// Called by RouteRepair::run(), RouteRepair::searchGap() and RouteRepair::enterGap().

// The configured cap bounds fast free probes, not a later explicit-budget retry.
// Called by RouteRepair::searchFromDriver() and routeUnboundWithPolicies().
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
// Trace a new unbound connection, or inspect a retained binding without changing it.
// Called by auditRouteCompletion(), previewUnboundNetRoute() and routeUnboundWithPolicies().
bool RouteRepair::searchFromDriver(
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
    bool preview_relocated_source)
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
    if (!unbound && !diagnostic_only)
        return false;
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
    const size_t free_states = !diagnostic_only && fast_free_probe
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
                return cb.joint_src[id].nodes.firstSetBit() >= 0 ||
                       follow(cb.joint_joint[id].nodes, CB_NODE_JOINT) ||
                       follow(cb.joint_local[id].nodes, CB_NODE_LOCAL);
            }

            if (cb.local_src[id].nodes.firstSetBit() >= 0 ||
                follow(cb.local_joint[id].nodes, CB_NODE_JOINT) ||
                follow(cb.local_local[id].nodes, CB_NODE_LOCAL))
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
        // Reject occupied nodes unavailable for retained-route reuse, including
        // the active trace. Cut previews still use the owner checks below.
        if (busy && released.empty() && !protected_nodes.contains(to) &&
            !detached.contains(to))
            return decision(false, "unavailable_lease");
        if ((kind == CB_NODE_LOCAL || kind == CB_NODE_JOINT) && to != sink &&
            to != source)
        {
            // An unrelated terminal pin with no outgoing physical arc cannot
            // complete this connection. Do not let these leaves consume the
            // bounded search frontier. Internal LOCAL bridges and dedicated
            // cross-Tile LOCAL links must remain searchable; this is topology,
            // not a congestion/deadend heuristic or an input-pin name check.
            if (terminal_branch(to))
            {
                // CB templates may require a neighbour type absent at this
                // Tile. Only a resolved physical continuation can make this
                // leaf useful.
                ++terminal_leaf_rejections;
                return decision(false, "terminal_leaf");
            }

        }

        if (kind == CB_NODE_JOINT ||
            (kind == CB_NODE_LOCAL && to != sink && to != source))
        {
            const bool terminal_tile = sameCoord(
                tile->coord, Coord{std::get<0>(sink), std::get<1>(sink)});
            // This also initializes the placement-owned LOCAL reservations.
            // Protect packed inputs on intermediate tiles, not only at the
            // final sink.
            const auto reserved = packedInputJointReservations(
                *tile, terminal_tile ? binding.to : nullptr,
                terminal_tile ? binding.to_port : std::string{});
            if ((kind == CB_NODE_JOINT && reserved.testBit(id)) ||
                (kind == CB_NODE_LOCAL &&
                 tile->input_local_reservations.count(id)))
                return decision(false, "packed_reservation");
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
         sink_tile->cb.local_busy.nodes.testBit(std::get<3>(sink))))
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
                node_search.repairing && withinEndpointSearchStart(tile.coord, node_search.aim)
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
                         bool terminal_only) -> bool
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

        if (trace && goal >= 0 && tile.cb.src_deadend.nodes.testBit(goal))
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
                    tile.cb.src_deadend.nodes.testBit(std::get<3>(step.node));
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
                    tile.cb.src_deadend.nodes.testBit(std::get<3>(step.node)) &&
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

                if (steps.size() >= free_states)
                {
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

                const int n = steps.size();
                best[label] = n;
                steps.push_back({next, current, hops, cost, next_goal});
                timer.add(RepairCounter::source_labels);
                traceRepairDecision("source_edge", step.node, next, "enqueue");
                completed = self(self, n, next_goal, depth + 1,
                                 terminal_only || terminal_landing);
                return completed || stopped || free_budget_limited;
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

    next_node(next_node, 0, -1, 1, false);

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

    else if (reached < 0 && grounding_preemption)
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
                local, dst, sink_tile->cb.joint_dst_deadend.nodes, [&](pnr::LocalPath path)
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
                    cb.local_busy.nodes.setBit(id);
                break;
            case CB_NODE_JOINT:
                cb.joint_busy.nodes.setBit(id);
                break;
            case CB_NODE_SRC:
                cb.src_busy.nodes.setBit(id);
                break;
            case CB_NODE_DST:
                cb.dst_busy.nodes.setBit(id);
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

    return false;
}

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
        return RouteRepair::searchFromDriver(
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
    return RouteRepair::searchFromDriver(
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
        return RouteRepair::searchFromDriver(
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

// Run gap repair for the requested binding under the caller's limits and preemption policy.
// Called by RouteDesign::repairTaskGapsImpl(), with calls in 5.2_join_retained_fragment.cpp,
// 6.1_close_nearby_gap.cpp, 6.2_finish_retained_gap.cpp, basic_grounding_detour.cpp,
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

// Construct one typed bridge edge with its destination lease.
// Used by trimGapBoundaries() and RouteRepair's GAP search and publication.
static Wire gapEdge(Coord from, int from_type, int from_node,
                    Coord to, int to_type, int to_node)
{
    Wire edge;
    edge.type = Wire::WIRE_ROUTE_EDGE;
    edge.from = from;
    edge.from_node_type = from_type;
    edge.from_node = from_node;
    edge.to = to;
    edge.to_node_type = to_type;
    edge.to_node = to_node;
    return edge;
}

// Restore a free driver DST or reuse the same incoming JUMP for the same source.
// Called by trimGapBoundaries() when restoring a detached incoming DST.
static bool mayRestoreGapDst(Tile &tile, int dst, const Wire &incoming,
                             const rtl::NetRouteBinding &binding)
{
    if (!tile.cb.dst_busy.nodes.testBit(dst))
        return true;
    const auto owners = findNetOwnersByNode(tile, CB_NODE_DST, dst);
    return !owners.empty() && std::ranges::all_of(owners, [&](const auto &owner)
    {
        if (!owner.net || owner.binding_index >= owner.net->routes.size())
            return false;
        auto &other = owner.net->routes[owner.binding_index];
        if (!rtl::sameRouteSource(binding.from, binding.from_port, other.from, other.from_port))
            return false;
        const auto *wires = routeBindingStorage(other);
        return wires && std::ranges::none_of(*wires, [&](const Wire &wire)
        {
            if (wire.landing_unrouted || wire.to != incoming.to || routeLandingDst(wire) != dst)
                return false;
            const auto departure = [](const Wire &jump)
            {
                return jump.type == Wire::WIRE_CROSSBAR
                    ? std::pair<int, int>{CB_NODE_SRC, jump.jump}
                    : std::pair<int, int>{jump.from_node_type, jump.from_node};
            };
            // Compare compact and typed departures by their node kind and number.
            // Called while checking a live owner's previous JUMP.
            return wire.from != incoming.from || departure(wire) != departure(incoming);
        });
    });
}

// Identify a retained SRC that already has a configured incoming Crossbar path.
// Called by RouteRepair::run() before looking for compatible sink-side DSTs.
static bool hasConnectedGapSrc(Tile &tile, int src)
{
    const auto owners = findNetOwnersByNode(tile, CB_NODE_SRC, src);
    return std::ranges::any_of(owners, [&](const auto &owner)
    {
        if (!owner.net || owner.binding_index >= owner.net->routes.size())
            return false;
        const auto *route = routeBindingStorage(owner.net->routes[owner.binding_index]);
        return route && std::ranges::any_of(*route, [&](const Wire &wire)
        {
            return (wire.type == Wire::WIRE_CROSSBAR && wire.from == tile.coord && wire.jump == src) ||
                   (wire.type == Wire::WIRE_ROUTE_EDGE && wire.to == tile.coord &&
                    wire.to_node_type == CB_NODE_SRC && wire.to_node == src);
        });
    });
}

static bool selectGapDriverBoundary(const rtl::NetRouteBinding &binding, const std::vector<Wire> &route,
                                    std::optional<size_t> driver_prefix_limit, Wire &gap,
                                    size_t &first, Tile *&restore_dst)
{
    const auto prefix_is_short_enough = [&]
    {
        return !driver_prefix_limit || first <= *driver_prefix_limit;
    };
    // Check whether the retained prefix excludes the visit Repair needs to reopen.
    // Called by the driver boundary walk in selectGapDriverBoundary().
    while (gap.from_node_type != CB_NODE_LOCAL || !prefix_is_short_enough())
    {
        if (first == 0)
            return false;
        const auto &edge = route[first - 1];
        if (gap.from_node_type == CB_NODE_DST && edge.to == gap.from &&
            routeLandingDst(edge) == gap.from_node)
        {
            auto *tile = Device::current().getTile(gap.from.x, gap.from.y);
            if (prefix_is_short_enough() && tile &&
                mayRestoreGapDst(*tile, gap.from_node, edge, binding))
            {
                restore_dst = tile;
                break;
            }
        }
        else if (edge.type != Wire::WIRE_ROUTE_EDGE && edge.type != Wire::WIRE_GAP)
            return false;
        else if (edge.to != gap.from || edge.to_node_type != gap.from_node_type ||
                 edge.to_node != gap.from_node)
            return false;

        --first;
        gap.from = edge.from;
        if (edge.type == Wire::WIRE_CROSSBAR)
        {
            gap.from_node_type = edge.pos == 0 ? CB_NODE_LOCAL : CB_NODE_DST;
            gap.from_node = edge.local;
        }
        else
        {
            gap.from_node_type = edge.from_node_type;
            gap.from_node = edge.from_node;
        }
    }

    return true;
}
// Find the preceding usable DST or LOCAL without releasing the driver's connected path.
// Called by trimGapBoundaries() and RouteRepair::run().
// Each preceding fragment records its own arrival, node type and ownership.

static bool trimGapBoundaries(rtl::Net &net, size_t binding_index, size_t index,
                              std::optional<size_t> driver_prefix_limit,
                              std::optional<Coord> sink_visit_to_remove = std::nullopt)
{
    auto &binding = net.routes[binding_index];
    auto &route = *routeBindingStorage(binding);
    Wire gap = route[index];
    size_t first = index, last = index + 1;
    // Rebuild through the first complete visit to the crowded sink-side Tile.
    size_t sink_suffix_begin = last;
    if (sink_visit_to_remove)
    {
        const auto suffix = route.begin() + last;
        const auto suffix_end = std::find_if(suffix, route.end(), [](const Wire &wire)
        {
            return wire.type == Wire::WIRE_GAP;
        });
        const auto departure = std::find_if(suffix, suffix_end, [&](const Wire &wire)
        {
            return wire.from == *sink_visit_to_remove && wire.from != wire.to &&
                   (wire.type == Wire::WIRE_ROUTE_EDGE || wire.type == Wire::WIRE_CROSSBAR);
        });
        if (departure == suffix_end)
            return false;
        sink_suffix_begin = departure - route.begin() + 1;
    }

    Tile *restore_dst = nullptr;
    if (!selectGapDriverBoundary(binding, route, driver_prefix_limit, gap, first, restore_dst))
        return false;

    std::optional<Wire> retained_jump;
    while (last < route.size())
    {
        const auto &edge = route[last];
        if (edge.from != gap.to)
            return false;
        if (edge.type == Wire::WIRE_TILE_PIN)
        {
            gap.to_node_type = CB_NODE_LOCAL;
            gap.to_node = edge.local;
            break;
        }
        if (edge.type == Wire::WIRE_GAP)
        {
            if (edge.from_node_type != gap.to_node_type || edge.from_node != gap.to_node)
                return false;
            gap.to = edge.to;
            gap.to_node_type = edge.to_node_type;
            gap.to_node = edge.to_node;
            ++last;
            continue;
        }
        if (edge.type == Wire::WIRE_ROUTE_EDGE &&
            (edge.from_node_type != gap.to_node_type || edge.from_node != gap.to_node))
            return false;
        if (edge.type == Wire::WIRE_ROUTE_EDGE &&
            (edge.from == edge.to || last < sink_suffix_begin))
        {
            gap.to = edge.to;
            gap.to_node_type = edge.to_node_type;
            gap.to_node = edge.to_node;
            ++last;
            continue;
        }
        if (edge.type == Wire::WIRE_CROSSBAR && edge.local != gap.to_node)
            return false;
        if (edge.type == Wire::WIRE_CROSSBAR && edge.jump < 0 && edge.from == edge.to)
        {
            ++last;
            continue;
        }
        if (edge.type == Wire::WIRE_CROSSBAR && edge.jump >= 0)
        {
            if (last < sink_suffix_begin)
            {
                gap.to = edge.to;
                gap.to_node_type = CB_NODE_DST;
                gap.to_node = edge.dst;
                ++last;
                continue;
            }

            retained_jump = gapEdge(edge.from, CB_NODE_SRC, edge.jump,
                                   edge.to, CB_NODE_DST, edge.dst);
            retained_jump->route_jump = edge.route_jump;
            retained_jump->landing_unrouted = edge.landing_unrouted;
            retained_jump->owns_dst = edge.owns_landing;
            gap.to_node_type = CB_NODE_SRC;
            gap.to_node = edge.jump;
            ++last;
        }
        break;
    }

    if ((gap.from_node_type != CB_NODE_DST && gap.from_node_type != CB_NODE_LOCAL) ||
        (gap.to_node_type != CB_NODE_SRC && gap.to_node_type != CB_NODE_LOCAL) ||
        gap.from_node < 0 || gap.to_node < 0 ||
        (!retained_jump && last >= route.size()))
        return false;

    if (first == index && last == index + 1 && !retained_jump &&
        gap.to_node_type == route[index].to_node_type && gap.to_node == route[index].to_node)
    {
        const bool driver_ready = !restore_dst ||
            (!route[first - 1].landing_unrouted && restore_dst->cb.dst_busy.nodes.testBit(gap.from_node) &&
             (route[first - 1].type == Wire::WIRE_CROSSBAR ? route[first - 1].owns_landing :
                                                            route[first - 1].owns_dst));
        const auto &departure = route[last];
        if (driver_ready && (departure.type != Wire::WIRE_ROUTE_EDGE || (departure.owns_from && !departure.shared)))
            return true;
    }

    preserveSurvivingSourcePrefix(net, binding_index, nullptr, first, last);
    std::vector<std::vector<Wire>> removed;
    removed.emplace_back(route.begin() + first, route.begin() + last);
    if (restore_dst)
    {
        auto &incoming = route[first - 1];
        incoming.landing_unrouted = false;
        if (incoming.type == Wire::WIRE_CROSSBAR)
            incoming.owns_landing = true;
        else
            incoming.owns_dst = true;
        restore_dst->cb.dst_busy.nodes.setBit(gap.from_node);
    }
    if (retained_jump)
        retained_jump->owns_from = true;
    else if (route[last].type == Wire::WIRE_ROUTE_EDGE)
    {
        route[last].shared = false;
        route[last].owns_from = true;
    }
    const auto at = route.erase(route.begin() + first, route.begin() + last);
    const auto boundary = route.insert(at, gap);
    if (retained_jump)
        route.insert(std::next(boundary), std::move(*retained_jump));
    // Publish the surviving claims and fragment indexes before releasing the old visit.
    refreshNetRouteTiles(net, removed);
    releaseRouteLeases(removed.front());
    return true;
}
// Normalize the GAP, releasing the selected excess Tile visit on either side.
// Called by RouteRepair::run() when normalizing a GAP or trimming a matching cut.
// Follow the actual fragments to find valid boundary nodes and retain their leases.

static std::optional<size_t> prefixBeforeGapVisit(const std::vector<Wire> &route, size_t prefix_end, Coord tile)
{
    const auto arrival = std::ranges::find_if(
        std::ranges::subrange(route.begin(), route.begin() + prefix_end) | std::views::reverse,
        [&](const Wire &wire)
        {
            return (wire.type == Wire::WIRE_CROSSBAR || wire.type == Wire::WIRE_ROUTE_EDGE) &&
                   wire.from != wire.to && wire.to == tile;
        });
    if (arrival.base() == route.begin())
        return std::nullopt;
    return size_t(arrival.base() - route.begin() - 1);
}
// Locate an earlier GAP start before the last entrance to a Tile in the selected part of the prefix.
// Called by RouteRepair::run() when the retained prefix uses up a Tile visit.

static bool visitGapGrounding(Tile &tile, int local, const NodeMask &reserved_joints,
                             const pnr::CrossbarSearchLimits &limits,
                             absl::FunctionRef<bool(int)> available_dst,
                             absl::FunctionRef<pnr::SearchStep(const pnr::TypedGroundingPath &)> visit)
{
    const auto blocked_joints = tile.cb.joint_busy.nodes | tile.cb.joint_dst_deadend.nodes |
                                reserved_joints | limits.used_joints;
    return pnr::Docking::visitLocalEndpoint(tile, local, pnr::LocalSearchDirection::input,
        [&](const pnr::BackwardTerminalNode &node)
        {
            switch (node.type)
            {
            case CB_NODE_DST:
                return available_dst(node.node);
            case CB_NODE_JOINT:
                return !blocked_joints.testBit(node.node);
            case CB_NODE_LOCAL:
                return !tile.cb.local_busy.nodes.testBit(node.node) &&
                       !tile.isPinNodeLeased(node.node) && !pnr::inputLocalReserved(tile, node.node) &&
                       !limits.used_locals.testBit(node.node);
            default:
                return false;
            }
        }, visit);
}
// Visit legal Grounding paths to a retained LOCAL through the shared full Crossbar search.
// Called by RouteRepair::run() to find entering DSTs and RouteRepair::enterGap() to join one.

bool RouteRepair::run(const pnr::BackwardTraceIndex *prepared_trace, bool use_moving_fanout_recovery)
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
    bool sink_visit_reopened = false;
    bool retried_both_sides = false;
    std::optional<size_t> driver_prefix_limit;
    std::optional<pnr::RouteSearchBudget> moving_gap_budget;
    size_t moving_gap_labels_left = max_states;
    bool direct_probe = false;
    while (hasRouteGaps(*route))
    {
        if ((cancelled && cancelled()) ||
            (moving_gap_budget && (moving_gap_labels_left == 0 ||
                                   pnr::RouteSearchBudget::expired(&*moving_gap_budget))))
            return false;
        const auto same_source = [&](const rtl::NetRouteBinding &other)
        {
            return rtl::sameRouteSource(binding.from, binding.from_port, other.from, other.from_port);
        };
        const auto first_gap = [](const auto &wires)
        {
            return std::ranges::find(wires, Wire::WIRE_GAP, &Wire::type);
        };
        const auto trim_matching_cuts = [&](const Wire &old, std::optional<size_t> limit)
        {
            std::unordered_set<rtl::Net *> owners{&net};
            for (Coord at : {old.from, old.to})
                if (auto *tile = Device::current().getTile(at.x, at.y))
                    for (auto &ref : tile->routedNets)
                        if (ref.peer)
                            owners.insert(ref.peer);

            const size_t old_index = first_gap(*route) - route->begin();
            if (!trimGapBoundaries(net, binding_index, old_index, limit))
                return false;
            for (auto *owner : owners)
                for (size_t other_index = 0; other_index < owner->routes.size(); ++other_index)
                {
                    auto &other = owner->routes[other_index];
                    auto *replica = routeBindingStorage(other);
                    if (!replica || replica == route || !same_source(other))
                        continue;
                    auto found = std::ranges::find_if(*replica, [&](const Wire &wire)
                    {
                        return wire.type == Wire::WIRE_GAP && wire.from == old.from && wire.to == old.to &&
                               wire.from_node_type == old.from_node_type && wire.from_node == old.from_node &&
                               wire.to_node_type == old.to_node_type && wire.to_node == old.to_node;
                    });
                    if (found == replica->end())
                        continue;
                    const size_t replica_index = found - replica->begin();
                    std::optional<size_t> replica_limit;
                    if (limit)
                    {
                        // Alias bindings can reach the same GAP through prefixes of different lengths.
                        const size_t rewind = old_index - *limit;
                        if (rewind > replica_index)
                            continue;
                        replica_limit = replica_index - rewind;
                        Wire candidate = *found;
                        size_t keep = replica_index;
                        Tile *restore = nullptr;
                        const Wire &selected = *first_gap(*route);
                        if (!selectGapDriverBoundary(other, *replica, replica_limit, candidate, keep, restore) ||
                            candidate.from != selected.from || candidate.from_node_type != selected.from_node_type ||
                            candidate.from_node != selected.from_node)
                            continue;
                    }
                    trimGapBoundaries(*owner, other_index, replica_index, replica_limit);
                }
            return true;
        };
        // Keep replicas of the same cut aligned while releasing the removed visits.
        // Called before a GAP starts searching.
        if (!moving_gap_budget && !driver_prefix_limit &&
            !trim_matching_cuts(Wire(*first_gap(*route)), std::nullopt))
            return false;

        const auto gap_at = first_gap(*route);
        Wire gap = *gap_at;
        const size_t gap_index = gap_at - route->begin();
        if (use_moving_fanout_recovery && !moving_gap_budget && gap_index > 1 &&
            gap.from_node_type == CB_NODE_DST && gap.to_node_type == CB_NODE_SRC)
        {
            moving_gap_budget.emplace("fastSearchGapForward");
            direct_probe = true;
        }
        const auto advance_direct_probe = [&](size_t boundary)
        {
            if (boundary > 1 && (*route)[boundary - 1].type != Wire::WIRE_TILE_PIN)
                driver_prefix_limit = boundary - 1;
            else
            {
                driver_prefix_limit.reset();
                direct_probe = false;
            }
        };
        // Try the preceding retained visit or resume ordinary Repair at the exact GAP.
        // Called after one short direct search or when a candidate start is unavailable.

        const auto retry_adjacent_jumps = [&]
        {
            if (!use_moving_fanout_recovery || retried_both_sides || gap_at->to_node_type != CB_NODE_SRC ||
                (cancelled && cancelled()) || pnr::InputRepairBudget::stopped())
                return false;
            const Wire retained_gap = *gap_at;
            const auto earlier = prefixBeforeGapVisit(*route, gap_index, retained_gap.from);
            if (!earlier || !trimGapBoundaries(net, binding_index, gap_index, std::nullopt, retained_gap.to))
                return false;
            driver_prefix_limit = earlier;
            retried_both_sides = true;
            traceRepairDecision("gap_repair", repairNode(retained_gap.from, retained_gap.from_node_type,
                                                         retained_gap.from_node),
                                repairNode(retained_gap.to, retained_gap.to_node_type, retained_gap.to_node),
                                "reopen_one_jump_each_side");
            return true;
        };
        // Release one disconnected sink-side JUMP and select the previous driver Tile without releasing its lease.
        // Called after exhausting a search or reaching a driver-side start that this binding cannot use.
        size_t prefix_size = gap_index;
        Tile *restore_dst = nullptr;
        if (driver_prefix_limit &&
            !selectGapDriverBoundary(binding, *route, driver_prefix_limit, gap, prefix_size, restore_dst))
        {
            if (direct_probe)
            {
                advance_direct_probe(0);
                continue;
            }
            if (retry_adjacent_jumps())
                continue;
            return false;
        }
        if (direct_probe && gap.from_node_type != CB_NODE_DST)
        {
            advance_direct_probe(0);
            continue;
        }
        PNR_ASSERT(gap.from_node_type != CB_NODE_SRC, "Repair GAP driver boundary cannot be SRC");
        PNR_ASSERT(gap.to_node_type != CB_NODE_DST, "Repair GAP sink boundary cannot be DST");
        auto &device = Device::current();
        Tile *start = device.getTile(gap.from.x, gap.from.y);
        Tile *finish = device.getTile(gap.to.x, gap.to.y);
        if (!finish || !finish->cb_type || gap.to_node < 0)
            return false;
        if (!start || !start->cb_type || gap.from_node < 0)
        {
            if (direct_probe)
            {
                advance_direct_probe(prefix_size);
                continue;
            }
            return false;
        }

        const bool debug_repair = std::getenv("SCALEPNR_DEBUG_ROUTE_REPAIR") != nullptr;
        if (debug_repair)
            std::fprintf(stderr, "REPAIR net=%s gap=(%d,%d)/%d:%d->(%d,%d)/%d:%d\n",
                         net.name.c_str(), gap.from.x, gap.from.y, gap.from_node_type, gap.from_node,
                         gap.to.x, gap.to.y, gap.to_node_type, gap.to_node);
        const int distance = std::max(std::abs(gap.to.x - gap.from.x), std::abs(gap.to.y - gap.from.y));
        if (auto *trace = RouteSearchTrace::current)
            trace->stream() << "REPAIR_SEARCH distance=" << distance
                            << " mode=" << (direct_probe ? "direct" :
                                distance <= FULL_SEARCH_START_RADIUS ? "full" : "angle") << '\n';
        const bool terminal_tail = gap.to_node_type == CB_NODE_LOCAL;
        const bool mapped_input = terminal_tail && std::next(gap_at) != route->end() &&
                                  std::next(gap_at)->type == Wire::WIRE_TILE_PIN;
        const NodeMask reserved_terminal_joints = mapped_input
            ? packedInputJointReservations(*finish, binding.to, binding.to_port) : NodeMask{};
        const auto boundary_is_owned = [&](Tile *tile, int type, int node)
        {
            const auto owners = findNetOwnersByNode(*tile, static_cast<CBNodeNameType>(type), node);
            const bool valid = !owners.empty() && std::ranges::all_of(owners, [&](const auto &ref)
            {
                return ref.net && ref.binding_index < ref.net->routes.size() &&
                       same_source(ref.net->routes[ref.binding_index]);
            });
            if (timer.enabled)
                std::fprintf(stderr, "REPAIR_BOUNDARY call=%llu tile=(%d,%d) type=%d node=%d owners=%zu result=%s\n",
                             static_cast<unsigned long long>(timer.id), tile->coord.x, tile->coord.y,
                             type, node, owners.size(), valid ? "accepted" : "missing_or_foreign_owner");
            return valid;
        };
        // Require the selected node's owners to use this physical output and port.
        // Called for the two boundaries of each candidate bridge.
        if (!boundary_is_owned(start, gap.from_node_type, gap.from_node))
        {
            if (direct_probe)
            {
                advance_direct_probe(prefix_size);
                continue;
            }
            if (driver_prefix_limit && retry_adjacent_jumps())
                continue;
            return false;
        }
        if (!boundary_is_owned(finish, gap.to_node_type, gap.to_node))
            return false;

        auto &finish_type = *finish->cb_type;
        finish_type.ensureDerivedMasks();
        NodeMask terminal_dsts;
        const bool shared_sink_approach = !terminal_tail && hasConnectedGapSrc(*finish, gap.to_node);
        if (terminal_tail)
        {
            visitGapGrounding(*finish, gap.to_node, reserved_terminal_joints, {},
                [&](int dst)
                {
                    if (!finish->cb.dst_busy.nodes.testBit(dst))
                        return true;
                    const auto owners = findNetOwnersByNode(*finish, CB_NODE_DST, dst);
                    return std::ranges::any_of(owners, [&](const auto &owner)
                    {
                        return owner.net && owner.binding_index < owner.net->routes.size() &&
                               same_source(owner.net->routes[owner.binding_index]);
                    });
                },
                [&](const pnr::TypedGroundingPath &path)
                {
                    terminal_dsts.setBit(path.node.node);
                    return pnr::SearchStep::stop;
                });
        }

        else
        {
            auto candidate_dsts = pnr::candidateDstsForSrc(*finish, gap.to_node,
                                                          /*ignore_reverse_joint_deadends=*/true);
            if (shared_sink_approach)
                for (const auto &[local, exits] : finish_type.local_src.values)
                    if (exits.nodes.testBit(gap.to_node))
                        candidate_dsts |= finish_type.dsts_reaching_local.get(local).nodes;
            pnr::visitSearchNodes(finish_type, CB_NODE_DST, candidate_dsts, [&](int dst)
            {
                bool usable;
                if (shared_sink_approach)
                {
                    SharedRepairEdges shared;
                    collectSharedRepairEdges(*finish, dst, binding, shared);
                    usable = shared.contains(gap.to_node);
                }
                else
                    usable = pnr::fastSearch(*finish, dst, {}, [](pnr::CrossbarExit) { return true; },
                                             gap.to_node, /*retained_src=*/true);
                if (usable)
                    terminal_dsts.setBit(dst);
                return false;
            });
        }
        const bool terminal_ingress_blocked = terminal_tail && terminal_dsts == NodeMask{};
        RouteOwnerQueries owner_queries;
        GapSearch search{.gap = gap,
                         .finish = *finish,
                         .binding = binding,
                         .timer = timer,
                         .owner_queries = owner_queries,
                         .cancelled = cancelled,
                         .reserved_terminal_joints = reserved_terminal_joints,
                         .terminal_dsts = terminal_dsts,
                         .terminal_tail = terminal_tail,
                         .shared_sink_approach = shared_sink_approach,
                         .debug_repair = debug_repair,
                         .label_limit = moving_gap_budget ? moving_gap_labels_left : max_states};
        bool search_timed_out = false;
        const auto search_from_dst = [&](Tile &tile, int dst)
        {
            const size_t allowance = moving_gap_budget ? moving_gap_labels_left : max_states;
            if (allowance == 0 || search_timed_out)
                return false;
            search.steps.assign(1, {&tile, dst, -1, 0, {}});
            search.path_departures.clear();
            search.path_departures.emplace(std::tuple{tile.coord.x, tile.coord.y, dst}, 0);
            search.label_limit = allowance;
            timer.add(RepairCounter::gap_labels);
            searchGap(search, prepared_trace, search_timed_out,
                      moving_gap_budget ? &*moving_gap_budget : nullptr, direct_probe);
            if (moving_gap_budget)
                moving_gap_labels_left = search.label_limit - std::min(search.label_limit, search.steps.size());
            return search.reached >= 0;
        };
        // Start Repair at the retained DST or the DST reached through a LOCAL Takeoff.
        // Called by hold_retained_visits() and search_takeoff().

        const auto search_takeoff = [&](CBNodeNameType kind, int node, Tile &target, int dst,
                                        const pnr::TypedGroundingPath *takeoff)
        {
            if (search_timed_out || target.cb.dst_busy.nodes.testBit(dst))
                return false;
            search.opening.clear();
            if (takeoff)
                pnr::Docking::appendLocalEndpointEdges(*takeoff, pnr::LocalSearchDirection::output,
                                                       search.opening);
            search.opening.push_back(gapEdge(start->coord, kind, node, target.coord, CB_NODE_DST, dst));
            return search_from_dst(target, dst);
        };
        // Trace one available JUMP or resolved LOCAL connection from the retained output.
        // Called by search_src() and hold_retained_visits().

        const auto search_src = [&](int src, const pnr::TypedGroundingPath *takeoff)
        {
            Device::JumpTargetCursor cursor;
            TileJumpTarget target;
            while (!search_timed_out && device.nextJumpTarget(*start, src, cursor, target))
                if (search_takeoff(CB_NODE_SRC, src, *target.tile, target.dst_node, takeoff))
                    return true;
            return false;
        };
        // Try the physically resolved landings of one SRC.
        // Called by hold_retained_visits() directly or from a LOCAL Takeoff.
        // Each physical landing can lead to a different continuation.
        bool searched_driver_boundary = false;
        bool sink_visits_exhausted = false;
        std::optional<size_t> prefix_visit_limit;
        std::optional<Coord> crowded_suffix_tile;
        Coord crowded_tile{};
        const auto hold_retained_visits = [&](auto &&hold, auto fragment, bool prefix) -> bool
        {
            for (; fragment != (prefix ? route->begin() + prefix_size : route->end()) &&
                   fragment->type != Wire::WIRE_GAP; ++fragment)
            {
                if (fragment->from == fragment->to ||
                    (fragment->type != Wire::WIRE_CROSSBAR &&
                     fragment->type != Wire::WIRE_ROUTE_EDGE))
                    continue;
                // The search counts both GAP boundaries. Count the other
                // visits at departures in the prefix and arrivals in the tail.
                const Coord at = prefix ? fragment->from : fragment->to;
                auto *tile = device.getTile(at.x, at.y);
                if (!tile)
                    return false;
                const pnr::RouteTileVisit visit{tile};
                if (!visit.accepted)
                {
                    crowded_tile = at;
                    prefix_visit_limit = prefix ? size_t(fragment - route->begin()) : prefix_size;
                    if (!prefix)
                        crowded_suffix_tile = at;
                    traceRepairDecision("gap_retained", repairNode(gap.from, gap.from_node_type, gap.from_node),
                                        repairNode(gap.to, gap.to_node_type, gap.to_node), "tile_visit_limit");
                    return false;
                }
                return hold(hold, fragment + 1, prefix);
            }
            if (prefix)
                return hold(hold, gap_at + 1, false);
            if (!pnr::RouteTileVisit::available(finish))
            {
                sink_visits_exhausted = true;
                traceRepairDecision("gap_retained", repairNode(gap.from, gap.from_node_type, gap.from_node),
                                    repairNode(gap.to, gap.to_node_type, gap.to_node), "no_sink_tile_visit");
                return false;
            }
            searched_driver_boundary = true;
            if (gap.from_node_type == CB_NODE_DST)
                return search_from_dst(*start, gap.from_node);
            const pnr::RouteTileVisit departure{start};
            if (!departure.accepted)
                return false;
            if (device.visitLocalTargets(*start, gap.from_node, [&](const TileLocalTarget &target)
            {
                return target.tile != start && target.node_type == CB_NODE_DST &&
                       search_takeoff(CB_NODE_LOCAL, gap.from_node, *target.tile, target.node, nullptr);
            }))
                return true;
            return pnr::Docking::visitLocalEndpoint(*start, gap.from_node, pnr::LocalSearchDirection::output,
                [&](const pnr::BackwardTerminalNode &node)
                {
                    return !congestionNodeMask(start->cb, node.type).testBit(node.node);
                },
                [&](const pnr::TypedGroundingPath &path)
                {
                    return search_src(path.node.node, &path) ? pnr::SearchStep::done : pnr::SearchStep::stop;
                });
        };
        // Hold the retained entrances and identify which side blocks the GAP search.
        // Called by RouteRepair::run() and recursively for each retained Tile.
        // Examine each physical fragment to distinguish inter-Tile moves from local arcs.
        if (terminal_dsts != NodeMask{})
            hold_retained_visits(hold_retained_visits, route->begin(), true);
        if (terminal_ingress_blocked)
            traceRepairDecision(
                "gap_terminal",
                repairNode(gap.from, gap.from_node_type, gap.from_node),
                repairNode(gap.to, gap.to_node_type, gap.to_node),
                "no_usable_ingress");
        if (debug_repair)
            std::fprintf(stderr, "REPAIR_GAP_RESULT states=%zu limit=%zu reached=%d timed_out=%d\n",
                         search.steps.size(), max_states, int(search.reached >= 0), search_timed_out);
        if (auto *trace = RouteSearchTrace::current)
            trace->stream() << "REPAIR_GAP_RESULT states=" << search.steps.size()
                            << " limit=" << max_states << " reached=" << (search.reached >= 0)
                            << " timed_out=" << search_timed_out << '\n';

        if (search.reached < 0)
        {
            if (direct_probe && !search_timed_out && moving_gap_labels_left != 0)
            {
                advance_direct_probe(terminal_dsts == NodeMask{} ? 0 : prefix_size);
                continue;
            }
            // Timeout does not establish that the boundaries need to change.
            // Return the timed-out binding to the scheduler's ordinary retry path.
            const bool can_reopen = use_moving_fanout_recovery && !search_timed_out && !retried_both_sides &&
                                    (!moving_gap_budget || moving_gap_labels_left != 0) &&
                                    !(cancelled && cancelled()) && !pnr::InputRepairBudget::stopped();
            if (can_reopen && prefix_visit_limit &&
                (driver_prefix_limit = prefixBeforeGapVisit(*route, *prefix_visit_limit, crowded_tile)))
            {
                traceRepairDecision("gap_driver", repairNode(gap.from, gap.from_node_type, gap.from_node),
                                    repairNode(gap.to, gap.to_node_type, gap.to_node), "reopen_excess_prefix_visit");
                continue;
            }
            if (can_reopen && crowded_suffix_tile &&
                trimGapBoundaries(net, binding_index, gap_at - route->begin(),
                                  std::nullopt, crowded_suffix_tile))
            {
                traceRepairDecision("gap_sink", repairNode(gap.from, gap.from_node_type, gap.from_node),
                                    repairNode(gap.to, gap.to_node_type, gap.to_node), "reopen_excess_suffix_visit");
                continue;
            }
            if (can_reopen && sink_visits_exhausted && !sink_visit_reopened &&
                (driver_prefix_limit = prefixBeforeGapVisit(*route, prefix_size, gap.to)))
            {
                sink_visit_reopened = true;
                traceRepairDecision("gap_sink", repairNode(gap.from, gap.from_node_type, gap.from_node),
                                    repairNode(gap.to, gap.to_node_type, gap.to_node), "reopen_sink_tile_visit");
                continue;
            }
            // A retained DST or transit LOCAL can have no usable departure.
            // Each retry searches from an earlier departure while the stored prefix stays leased.
            if (can_reopen && searched_driver_boundary && search.steps.size() < max_states &&
                prefix_size > 0 && (*route)[prefix_size - 1].type != Wire::WIRE_TILE_PIN)
            {
                driver_prefix_limit = prefix_size - 1;
                traceRepairDecision("gap_driver", repairNode(gap.from, gap.from_node_type, gap.from_node),
                                    repairNode(gap.to, gap.to_node_type, gap.to_node),
                                    "reopen_stalled_driver_visit");
                continue;
            }
            if (can_reopen && search.steps.size() < max_states && retry_adjacent_jumps())
                continue;
            // Inspect the failed frontier before the routing caller releases
            // the affected net.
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
                    mask("src_busy", tile.cb.src_busy.nodes);
                    mask("dst_busy", tile.cb.dst_busy.nodes);
                    mask("joint_busy", tile.cb.joint_busy.nodes);
                    std::cout << '\n';
                    node(tile, CB_NODE_DST, step.dst);
                    if (!tile.cb_type)
                        continue;
                    const auto *sources = pnr::CrossbarTraversal::srcNodes(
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

            // One selected-call summary distinguishes an empty frontier from a
            // cap.
            if (timer.enabled)
                std::fprintf(
                    stderr,
                    "REPAIR_OUTCOME call=%llu result=gap_unreached labels=%zu "
                    "max_states=%zu max_hops=%d terminal_ingress_blocked=%d\n",
                    static_cast<unsigned long long>(timer.id), search.steps.size(),
                    max_states, max_hops, terminal_ingress_blocked);
            if (debug_repair)
                std::fprintf(stderr, "REPAIR failed states=%zu limit=%zu\n",
                             search.steps.size(), max_states);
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
                    const auto *sources = pnr::CrossbarTraversal::srcNodes(
                        *(step.tile->cb_type), CB_NODE_DST, step.dst);
                    if (!sources)
                        continue;
                    for (int src : *sources)
                    {
                        if (step.tile->cb.src_busy.nodes.testBit(src))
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
        if (terminal_tail && !mapped_input && search.typed_grounding.empty())
        {
            const auto grounding = replacement.back();
            replacement.pop_back();
            int kind = CB_NODE_DST;
            int node = grounding.local;
            bool owns_from = grounding.owns_dst;
            const auto append = [&](int next_kind, int next)
            {
                auto &edge = replacement.emplace_back(gapEdge(gap.to, kind, node, gap.to, next_kind, next));
                edge.owns_from = owns_from;
                owns_from = false;
                kind = next_kind;
                node = next;
            };
            // Keep the retained relay's LOCAL lease on the existing tail fragment.
            // Called when the GAP ends at an internal LOCAL rather than a mapped input.
            if (grounding.joint2 >= 0)
                append(CB_NODE_JOINT, grounding.joint2);
            if (grounding.joint >= 0)
                append(CB_NODE_JOINT, grounding.joint);
            append(CB_NODE_LOCAL, gap.to_node);
            replacement.back().owns_dst = false;
        }

        if (cancelled && cancelled())
            return false;
        if (driver_prefix_limit &&
            !trim_matching_cuts(Wire(*gap_at), driver_prefix_limit))
            return false;
        driver_prefix_limit.reset();
        retried_both_sides = false;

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
                               w.from_node_type == gap.from_node_type &&
                               w.from_node == gap.from_node &&
                               w.to_node_type == gap.to_node_type &&
                               w.to_node == gap.to_node;
                    });
                if (found == wires->end())
                    continue;
                std::vector<Wire> next(wires->begin(), found);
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

        if (edits.empty())
            return false;
        for (const auto &w : replacement)
        {
            auto *tile = Device::current().getTile(w.from.x, w.from.y);
            if (w.type == Wire::WIRE_ROUTE_EDGE)
            {
                if (w.owns_from)
                    RepairNodeLease::nodeMask(tile->cb, w.from_node_type).setBit(w.from_node);
                if (w.owns_dst)
                {
                    auto &target = *Device::current().getTile(w.to.x, w.to.y);
                    RepairNodeLease::nodeMask(target.cb, w.to_node_type).setBit(w.to_node);
                }
                continue;
            }
            if (w.jump >= 0)
                tile->cb.src_busy.nodes.setBit(w.jump);
            if (w.owns_landing)
                Device::current().getTile(w.to.x, w.to.y)->cb.dst_busy.nodes.setBit(w.dst);
            if (w.owns_dst)
                tile->cb.dst_busy.nodes.setBit(w.local);
            if (w.joint >= 0)
                tile->cb.joint_busy.nodes.setBit(w.joint);
            if (w.joint2 >= 0)
                tile->cb.joint_busy.nodes.setBit(w.joint2);
        }

        for (auto &edit : edits)
            edit.route->swap(edit.next);
        std::unordered_map<rtl::Net *, std::vector<std::vector<Wire>>> affected;
        for (auto &edit : edits)
            affected[edit.net].push_back(std::move(edit.next));
        for (const auto &[n, old] : affected)
            refreshNetRouteTiles(*n, old);
        sink_visit_reopened = false;
        direct_probe = false;
        moving_gap_budget.reset();
        moving_gap_labels_left = max_states;
        timer.next("exact_gap_search");
    }

    timer.success = true;
    return true;
}
// Close retained GAPs and share the Moving Fanouts search allowance across earlier driver DSTs.
// Called by repairNetRouteGaps() and RouteDesign::repairTaskGapsImpl().

// Assemble the selected physical jumps, followed by Grounding for an input endpoint.
// Used by run() and the GAP search after the recursive search succeeds.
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
        if (step.local_relay < 0 && step.bridges.empty())
        {
            if (!bridge.empty() && bridge.back().type == Wire::WIRE_ROUTE_EDGE)
            {
                edge.owns_landing = true;
                bridge.back().owns_from = false;
            }
            bridge.push_back(edge);
            continue;
        }

        if (!bridge.empty() && bridge.back().type == Wire::WIRE_ROUTE_EDGE)
            bridge.back().owns_from = false;
        auto landing = typed(edge.from, CB_NODE_SRC, edge.jump, edge.to, CB_NODE_DST, edge.dst);
        landing.owns_dst = false;
        landing.route_jump = edge.route_jump;
        bridge.push_back(landing);
        CBNodeNameType next_type = CB_NODE_SRC;
        int next_node = edge.jump;
        if (step.bridges.empty())
        {
            bridge.push_back(typed(edge.from, CB_NODE_LOCAL, step.local_relay,
                                   edge.from, next_type, next_node));
            next_type = CB_NODE_LOCAL;
            next_node = step.local_relay;
        }
        else
        {
            for (const auto &relay : std::views::reverse(step.bridges))
            {
                bridge.push_back(typed(edge.from, relay.type, relay.node,
                                       edge.from, next_type, next_node));
                next_type = relay.type;
                next_node = relay.node;
            }
        }
        auto entry = typed(edge.from, CB_NODE_DST, edge.local, edge.from, next_type, next_node);
        entry.owns_from = edge.owns_dst;
        bridge.push_back(entry);
    }
    std::reverse(bridge.begin(), bridge.end());
    bridge.insert(bridge.begin(), opening.begin(), opening.end());
    if (!typed_grounding.empty())
        bridge.insert(bridge.end(), typed_grounding.begin(), typed_grounding.end());
    else if (terminal_tail)
        bridge.push_back(grounding);
    else
    {
        CBNodeNameType kind = CB_NODE_DST;
        int node = grounding.local;
        bool owns_from = grounding.owns_dst;
        const auto append = [&](CBNodeNameType next_kind, int next)
        {
            auto &edge = bridge.emplace_back(typed(gap.to, kind, node, gap.to, next_kind, next));
            edge.owns_from = owns_from;
            owns_from = false;
            kind = next_kind;
            node = next;
        };
        // Append the switches to the retained SRC, leaving its lease on the retained JUMP.
        // Called by buildBridge() for an SRC at the sink-side GAP boundary.
        if (terminal_relay >= 0)
            append(CB_NODE_LOCAL, terminal_relay);
        if (grounding.joint2 >= 0)
            append(CB_NODE_JOINT, grounding.joint2);
        if (grounding.joint >= 0)
            append(CB_NODE_JOINT, grounding.joint);
        append(CB_NODE_SRC, gap.to_node);
        bridge.back().owns_dst = false;
    }
}

using FreeGapArrivals = absl::flat_hash_set<std::pair<Tile *, int>>;

static bool freeGapMayReachIsland(Tile &start, int dst, const Tile &finish, int finish_dst,
                                 const pnr::CrossbarSearchLimits &start_limits, int remaining_hops,
                                 absl::FunctionRef<bool()> stopped)
{
    std::array<std::pair<const Tile *, int>, 8> visited;
    size_t visited_count = 0;
    const pnr::CrossbarSearchLimits unrestricted;
    const auto &device = Device::current();
    const auto visit = [&](auto &recurse, Tile &tile, int arrival, int hops_left) -> bool
    {
        if (stopped())
            return true;
        const std::pair<const Tile *, int> key{&tile, arrival};
        const auto end = visited.begin() + visited_count;
        if (std::find(visited.begin(), end, key) != end)
            return false;
        if (visited_count == visited.size() || hops_left == 0 || !tile.cb_type)
            return true;
        visited[visited_count++] = key;

        // Other Tiles use live leases alone, so ignored path claims can only add possible exits.
        const auto &limits = &tile == &start ? start_limits : unrestricted;
        NodeMask tested_sources;
        return pnr::fastSearch(tile, arrival, limits, [&](pnr::CrossbarExit exit)
        {
            if (tested_sources.testBit(exit.src))
                return false;
            tested_sources.setBit(exit.src);
            Device::JumpTargetCursor cursor;
            TileJumpTarget target;
            while (device.nextJumpTarget(tile, exit.src, cursor, target))
            {
                if (stopped())
                    return true;
                if (!pnr::withinSearchWindow(target.tile->coord, finish.coord, FULL_SEARCH_RADIUS))
                    continue;
                if (target.tile == &finish && target.dst_node == finish_dst)
                    return true;
                if (tile.cb.src_deadend.nodes.testBit(exit.src) ||
                    target.tile->cb.dst_busy.nodes.testBit(target.dst_node))
                    continue;
                if (recurse(recurse, *target.tile, target.dst_node, hops_left - 1))
                    return true;
            }
            return false;
        }, -1, false, finish.coord - tile.coord, stopped);
    };
    // Follow each free arrival once and leave the search available when the proof is incomplete.
    // Called by freeGapMayReachIsland() and recursively for each eligible physical jump.
    // Each resolved landing needs its own Tile, lease and reachability checks.
    return visit(visit, start, dst, remaining_hops);
}
// Rule out a join to the retained island when a small free component is exhausted.
// Called by the departure classifier in RouteRepair::searchGap().

static bool collectSmallFreeGapComponent(Tile &landing, int dst, Coord destination,
                                         const pnr::IncomingSources &incoming,
                                         FreeGapArrivals &arrivals,
                                         absl::FunctionRef<bool()> stopped)
{
    constexpr size_t max_probe_arrivals = 64;
    if (arrivals.contains({&landing, dst}))
        return true;
    if (arrivals.size() == max_probe_arrivals || stopped())
        return false;
    arrivals.emplace(&landing, dst);

    bool indexed = false, complete = true;
    incoming(landing.coord, CB_NODE_DST, dst, [&](Coord at, CBNodeNameType kind, int src)
    {
        indexed = true;
        if (!complete || !pnr::withinSearchWindow(at, destination, FULL_SEARCH_RADIUS))
            return;
        auto *tile = Device::current().getTile(at.x, at.y);
        if (kind != CB_NODE_SRC || !tile || !tile->cb_type || src < 0 || src >= CB_MAX_NODES)
        {
            complete = false;
            return;
        }
        if (tile->cb.src_busy.nodes.testBit(src))
            return;
        const NodeMask predecessors = pnr::candidateDstsForSrc(*tile, src, /*ignore_reverse_joint_deadends=*/true) &
                                      ~tile->cb.dst_busy.nodes;
        complete = !pnr::visitSearchNodes(*tile->cb_type, CB_NODE_DST, predecessors, [&](int predecessor)
        {
            return pnr::fastSearch(*tile, predecessor, {}, [](pnr::CrossbarExit) { return true; },
                        src, false, destination - tile->coord, stopped) &&
                   !collectSmallFreeGapComponent(*tile, predecessor, destination, incoming, arrivals, stopped);
        });
    });
    return complete && (indexed || !landing.incoming_dst_nodes.testBit(dst));
}
// Find all free arrivals that could reach a retained DST when its component is small.
// Called by RouteRepair::searchGap() and recursively for each new predecessor.
// Each physical predecessor needs its own Crossbar arcs and live lease checks.

// Bind retained GAP boundaries to the shared forward and reverse engines.
// Called by RouteRepair::run().
void RouteRepair::searchGap(GapSearch &search, const pnr::BackwardTraceIndex *prepared_trace,
                            bool &timed_out, pnr::RouteSearchBudget *budget, bool direct_only)
{
    const size_t label_allowance = search.label_limit;
    int finish_dst = -1;
    const bool multiple_arrivals = search.terminal_dsts.for_each_set_bit([&](int dst)
    {
        if (finish_dst >= 0)
            return true;
        finish_dst = dst;
        return false;
    });
    FreeGapArrivals free_arrivals;
    bool free_component_checked = false;
    bool free_component_closed = false;
    enum class GapDeparture { blocked, shared_in_window, reverse };
    const auto departure_kind = [&](const pnr::ForwardRouteSearch &forward,
                                    const pnr::SearchPosition &position,
                                    const pnr::CrossbarSearchLimits &limits)
    {
        auto &tile = position.tile;
        if (limits.shared_jumps.empty())
        {
            if (freeGapMayReachIsland(tile, position.dst, search.finish, finish_dst,
                                      limits, max_hops - position.depth, forward.stopped))
                return GapDeparture::reverse;
            traceRepairDecision("gap_window", repairNode(tile.coord, CB_NODE_DST, position.dst),
                                repairNode(search.gap.to, CB_NODE_DST, finish_dst),
                                "closed_free_component");
            return GapDeparture::blocked;
        }
        auto &device = Device::current();
        bool shared_in_window = false;
        const bool needs_reverse = pnr::fastSearch(tile, position.dst, limits, [&](pnr::CrossbarExit exit)
        {
            Device::JumpTargetCursor cursor;
            TileJumpTarget target;
            const bool source_busy = tile.cb.src_busy.nodes.testBit(exit.src);
            const auto [first, last] = limits.shared_jumps.equal_range(exit.src);
            while (device.nextJumpTarget(tile, exit.src, cursor, target))
            {
                if (!source_busy)
                {
                    if ((target.tile == &search.finish && target.dst_node == finish_dst) ||
                        !target.tile->cb.dst_busy.nodes.testBit(target.dst_node))
                        return true;
                    continue;
                }
                if (std::none_of(first, last, [&](const auto &entry)
                    {
                        return entry.second.to == target.tile->coord &&
                               entry.second.dst == target.dst_node;
                    }))
                    continue;
                if (!pnr::withinSearchWindow(target.tile->coord, search.gap.to, FULL_SEARCH_RADIUS))
                    return true;
                shared_in_window = true;
            }
            return false;
        }, -1, false, search.gap.to - tile.coord, forward.stopped);
        return needs_reverse ? GapDeparture::reverse
            : shared_in_window ? GapDeparture::shared_in_window : GapDeparture::blocked;
    };
    // Classify departures, checking for a closed component when there is no shared exit.
    // Called by the entry callback in searchGap().
    // Each eligible SRC can have several landings with different physical owners and coordinates.

    const auto enter = [&](const pnr::ForwardRouteSearch &, const pnr::SearchPosition &position,
                           pnr::CrossbarSearchLimits &limits, bool replaying)
    {
        if (!replaying && &position.tile == &search.finish &&
            !search.terminal_dsts.testBit(position.dst) && !pnr::RouteTileVisit::available(&position.tile))
        {
            traceRepairDecision("gap_window", repairNode(position.tile.coord, CB_NODE_DST, position.dst),
                                repairNode(search.gap.to, search.gap.to_node_type, search.gap.to_node),
                                "retained_island_requires_another_tile_visit");
            return pnr::SearchStep::stop;
        }
        return enterGap(search, position, limits);
    };
    // Check the reached endpoint and collect the active route claims.
    // Called by the direct and bridged GAP trace.

    const auto nearby_probe = [&](const pnr::ForwardRouteSearch &forward,
                                  const pnr::SearchPosition &position,
                                  const pnr::CrossbarSearchLimits &limits)
    {
        if (position.nearby_start_depth < 0 || !incoming_sources || finish_dst < 0)
            return pnr::SearchStep::expand;

        // A free arrival can lead to the retained end only through other free
        // DSTs. Reject it only if the reverse component from every compatible
        // sink-side DST is closed and the arrival is outside their union.
        if (prepared_trace && position.depth != 0 &&
            !position.tile.cb.dst_busy.nodes.testBit(position.dst))
        {
            if (!free_component_checked)
            {
                free_component_checked = true;
                free_component_closed = !search.terminal_dsts.for_each_set_bit([&](int dst)
                {
                    return !collectSmallFreeGapComponent(
                        search.finish, dst, search.gap.to, incoming_sources, free_arrivals, forward.stopped);
                });
            }
            if (free_component_closed && !free_arrivals.contains({&position.tile, position.dst}))
            {
                traceRepairDecision("gap_window", repairNode(position.tile.coord, CB_NODE_DST, position.dst),
                                    repairNode(search.gap.to, search.gap.to_node_type, search.gap.to_node),
                                    "outside_free_end_component");
                return pnr::SearchStep::stop;
            }
        }

        if (search.terminal_tail || multiple_arrivals)
            return pnr::SearchStep::expand;

        const auto &record = search.steps[position.label];
        if (record.parent < 0 || record.edge.shared || position.depth == position.nearby_start_depth)
        {
            const auto departure = departure_kind(forward, position, limits);
            if (departure == GapDeparture::blocked)
                return pnr::SearchStep::stop;
            // Follow a same-source jump inside this window before trying another reverse probe.
            if (departure == GapDeparture::reverse &&
                joinGapBackward(search, position, forward, prepared_trace, finish_dst, label_allowance))
                return pnr::SearchStep::done;
        }
        return pnr::SearchStep::expand;
    };
    // Skip free arrivals outside all proved sink-side components and retain eligible shared prefixes.
    // Called by the shared forward engine for live GAP frames and exact replays.
    const auto visit = [&](const pnr::SearchPosition &position, const pnr::CrossbarSearchLimits &limits,
                           pnr::CrossbarExit exit, const TileJumpTarget &target)
    {
        return visitGapHop(search, position, limits, exit, target);
    };
    const auto backtrack = [&](const pnr::SearchPosition &position, const TileJumpTarget &target)
    {
        const auto [x, y] = position.tile.coord;
        search.path_departures.at({x, y, position.dst}) = 0;
        search.path_departures.erase({target.tile->coord.x, target.tile->coord.y, target.dst_node});
    };
    const auto stopped = [&] { return search.cancelled && search.cancelled(); };
    const auto has_capacity = [&] { return search.steps.size() < search.label_limit; };
    const pnr::ForwardRouteSearch forward{search.gap.to, enter, visit, backtrack, stopped, has_capacity,
                                           pnr::ForwardRouteSearch::NearbyProbe{nearby_probe}};
    constexpr size_t direct_gap_hops = 4;
    pnr::SearchPosition root{*search.steps.front().tile, search.steps.front().dst, 0};
    if (direct_only)
        root.depth_limit = std::min(direct_gap_hops, static_cast<size_t>(max_hops));
    if (!pnr::fastSearch(forward, root, nullptr, false, &timed_out, budget, direct_only))
        search.reached = -1;
}
// Search once between the chosen GAP boundaries, pruning closed free components and reporting a root timeout.
// Called by RouteRepair::run().

// Supply exact retained and same-source joins for the reverse full search.
// Called by RouteRepair::searchGap().
bool RouteRepair::joinGapBackward(GapSearch &search, const pnr::SearchPosition &anchor,
                                 const pnr::ForwardRouteSearch &forward,
                                 const pnr::BackwardTraceIndex *prepared_trace, int finish_dst,
                                 size_t label_allowance)
{
    auto &start = anchor.tile;
    if (static_cast<size_t>(anchor.depth) >= anchor.depth_limit)
        return false;
    const size_t forward_reserve = label_allowance - label_allowance / 4;
    size_t reverse_label_floor = forward_reserve;
    const auto stopped = [&]
    {
        return search.label_limit <= reverse_label_floor || !forward.has_capacity() ||
               pnr::InputRepairBudget::stopped() || (search.cancelled && search.cancelled());
    };
    if (stopped())
        return false;

    struct ForwardPrefixHop
    {
        Tile &departure;
        pnr::CrossbarExit exit;
        Tile &landing;
        int dst;
        int parent;
    };
    std::vector<ForwardPrefixHop> forward_prefixes;
    absl::flat_hash_map<std::pair<Tile *, int>, int> prefix_by_arrival;
    absl::flat_hash_map<Tile *, NodeMask> forward_arrivals;
    const size_t prefix_limit = std::min<size_t>(512, label_allowance / 8);
    constexpr int prefix_hops = 3;
    const auto prefix_stopped = [&]
    {
        return forward_prefixes.size() >= prefix_limit || stopped();
    };
    // Keep the prefix walk inside the reverse search's shared GAP allowance.
    // Called by collect_forward_prefixes() before traversing a physical landing.
    const auto collect_forward_prefixes = [&](auto &collect, Tile &tile, int dst,
                                               int parent, int hops_left) -> void
    {
        if (!tile.cb_type || prefix_stopped())
            return;
        pnr::fastSearch(tile, dst, {}, [&](pnr::CrossbarExit exit)
        {
            Device::JumpTargetCursor cursor;
            TileJumpTarget target;
            while (!prefix_stopped() &&
                   Device::current().nextJumpTarget(tile, exit.src, cursor, target))
            {
                if (!pnr::withinSearchWindow(target.tile->coord, search.gap.to, FULL_SEARCH_RADIUS))
                    continue;
                const bool retained = target.tile == &search.finish && target.dst_node == finish_dst;
                if (!retained && (!target.tile->cb_type ||
                    target.tile->cb.dst_deadend.nodes.testBit(target.dst_node) ||
                    target.tile->cb.dst_busy.nodes.testBit(target.dst_node) ||
                    tile.cb.src_deadend.nodes.testBit(exit.src)))
                    continue;
                const auto key = std::pair{target.tile, target.dst_node};
                if (key == std::pair{&start, anchor.dst} || prefix_by_arrival.contains(key))
                    continue;
                const pnr::RouteTileVisit visit{target.tile == &tile ? nullptr : target.tile};
                if (!visit.accepted)
                    continue;
                if (!pnr::InputRepairBudget::expand())
                    return true;
                --search.label_limit;
                pnr::countRouteSearchExpansion(pnr::RouteSearchEngine::repair_full);
                search.timer.expand(repairNode(target.tile->coord, CB_NODE_DST, target.dst_node));
                const int label = static_cast<int>(forward_prefixes.size());
                prefix_by_arrival.emplace(key, label);
                forward_arrivals[target.tile].setBit(target.dst_node);
                forward_prefixes.push_back({tile, exit, *target.tile, target.dst_node, parent});
                if (!retained && hops_left > 1)
                    collect(collect, *target.tile, target.dst_node, label, hops_left - 1);
            }
            return prefix_stopped();
        }, -1, false, search.gap.to - tile.coord, prefix_stopped);
    };
    // Index short free prefixes by exact physical arrival while leaving leases to the replay.
    // Called by joinGapBackward() and recursively for each new physical arrival.
    // Each SRC can have several physical landings, each with its own leases and child exits.
    if (prepared_trace && max_hops - anchor.depth >= prefix_hops)
        collect_forward_prefixes(collect_forward_prefixes, start, anchor.dst, -1, prefix_hops);

    absl::flat_hash_map<std::tuple<int, int, int>, std::span<const Wire>> shared_prefixes;
    if (start.cb.dst_busy.nodes.testBit(anchor.dst))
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

    const auto replay = [&](const pnr::SearchJump *suffix)
    {
        const bool joined = pnr::fastSearch(forward, anchor, suffix, true);
        if (!joined)
            search.reached = -1;
        return joined;
    };
    // Replay an exact proof with the ordinary GAP ownership and route-assembly checks.
    // Called by joinGapBackward() for both existing and new forward prefixes.
    const auto replay_forward_prefix = [&](auto &replay_prefix, int label,
                                            const pnr::SearchJump *suffix) -> bool
    {
        const auto &hop = forward_prefixes[label];
        const auto *next = suffix ? &suffix->landing : &search.finish;
        const pnr::RouteTileVisit visit{
            next == &hop.landing || &hop.departure == &hop.landing ? nullptr : &hop.landing};
        if (!visit.accepted)
            return false;
        const pnr::SearchJump proof{hop.exit, hop.landing, hop.dst, suffix};
        return hop.parent < 0 ? replay(&proof) : replay_prefix(replay_prefix, hop.parent, &proof);
    };
    // Keep the prefix jumps and their Tile visits on the stack for the stitched proof.
    // Called by join() and recursively until it reaches the original forward anchor.
    const auto join = [&](Tile &tile, int dst, const pnr::SearchJump *suffix)
    {
        if (&tile == &start && dst == anchor.dst)
            return replay(suffix);
        const auto known = shared_prefixes.find({tile.coord.x, tile.coord.y, dst});
        if (known != shared_prefixes.end())
        {
            const pnr::RouteTileVisit visit{suffix && &suffix->landing == &tile ? nullptr : &tile};
            if (visit.accepted && pnr::replaySearchPrefix(known->second, suffix, replay))
                return true;
        }
        const auto prefix = prefix_by_arrival.find({&tile, dst});
        return prefix != prefix_by_arrival.end() &&
               replay_forward_prefix(replay_forward_prefix, prefix->second, suffix);
    };
    // Prove the full bridge from the exact anchor, a retained prefix, or a free prefix.
    // Called by visitReverseRoute() at each attempted join.
    const auto expand = [&](Tile &tile, int dst)
    {
        if (!pnr::InputRepairBudget::expand())
            return false;
        --search.label_limit;
        pnr::countRouteSearchExpansion(pnr::RouteSearchEngine::repair_full);
        search.timer.expand(repairNode(tile.coord, CB_NODE_DST, dst));
        return true;
    };
    const auto matching_arrivals = [&](Tile &tile) -> const NodeMask *
    {
        const auto found = forward_arrivals.find(&tile);
        return found == forward_arrivals.end() ? nullptr : &found->second;
    };
    // Borrow the exact DST mask for this Tile's short forward prefixes.
    // Called by visitReverseRoute() before descending into other predecessors.
    const bool sole_join = shared_prefixes.empty() && prefix_by_arrival.empty();
    const pnr::IncomingSources window_incoming =
        [&](Coord at, CBNodeNameType kind, int node, const pnr::VisitIncomingSource &visit)
    {
        incoming_sources(at, kind, node, [&](Coord from, CBNodeNameType from_kind, int from_node)
        {
            if (pnr::withinSearchWindow(from, search.gap.to, FULL_SEARCH_RADIUS))
                visit(from, from_kind, from_node);
        });
    };
    // Filter the incoming physical links to the GAP destination's full-search window.
    // Called by the backward search and the bounded bridge in joinGapBackward().
    pnr::ReverseRouteSearch reverse{
        .incoming = window_incoming, .expand = expand, .join = join, .stopped = stopped,
        .anchor = anchor.tile.coord, .prepared_trace = prepared_trace,
        .sole_join_tile = sole_join ? &start : nullptr, .sole_join_dst = anchor.dst};
    if (!forward_arrivals.empty())
        reverse.forward_arrivals.emplace(matching_arrivals);
    const int hops = static_cast<int>(std::min<size_t>(
        anchor.depth_limit - anchor.depth,
        std::min(max_hops - anchor.depth, pnr::dockingHopLimit(FULL_SEARCH_RADIUS))));
    const auto reverse_join = [&]
    {
        const bool joined = pnr::fastSearch(reverse, search.finish, finish_dst, hops);
        if (!joined)
            search.reached = -1;
        return joined;
    };
    // Clear a proof that the timed reverse search did not accept.
    // Called by the short probe and fallback in joinGapBackward().
    const size_t bridge_labels = label_allowance / 8;
    const auto &arrival = search.steps[anchor.label];
    const bool enters_from_outside = arrival.parent >= 0 && !arrival.edge.shared &&
        anchor.depth == anchor.nearby_start_depth;
    if (prepared_trace && (anchor.depth == 0 || enters_from_outside) && hops > 1 && bridge_labels > 2)
    {
        const size_t first_reverse_limit = std::min<size_t>(128, bridge_labels);
        const size_t probe_floor = search.label_limit - first_reverse_limit;
        reverse_label_floor = std::max(forward_reserve, probe_floor);
        if (reverse_join())
            return true;
        if (search.label_limit > probe_floor)
            return false;
        reverse_label_floor = forward_reserve;
        const int bridge_hops = static_cast<int>(std::min<size_t>(anchor.depth_limit - anchor.depth,
            std::min(max_hops - anchor.depth, hops + prefix_hops)));
        const auto terminal = NodeMask{0, 1} << finish_dst;
        if (pnr::findGapBridge(reverse, anchor, search.finish, terminal, bridge_hops, bridge_labels))
            return true;
        search.reached = -1;
    }
    return reverse_join();
}
// Join exact prefixes and try a bounded bridge from both retained ends before the recursive fallback.
// Called by RouteRepair::searchGap().

// Check whether a typed bridge reuses a node already claimed by the active GAP path.
// Called by RouteRepair::enterGap() for retained and shared departures.
bool usesActiveGapBridge(std::span<const pnr::CrossbarBridge> bridges,
                         const pnr::CrossbarSearchLimits &limits)
{
    return std::ranges::any_of(bridges, [&](const auto &bridge)
    {
        return (bridge.type == CB_NODE_LOCAL ? limits.used_locals : limits.used_joints)
            .testBit(bridge.node);
    });
}

// Test the exact GAP end and collect additional claims from active visits to this Tile.
// Called by RouteRepair::searchGap().
pnr::SearchStep RouteRepair::enterGap(GapSearch &search, const pnr::SearchPosition &position,
                                     pnr::CrossbarSearchLimits &limits)
{
    using pnr::SearchStep;
    auto &timer = search.timer;
    const auto &gap = search.gap;
    auto *finish = &search.finish;
    const auto &reserved_terminal_joints = search.reserved_terminal_joints;
    const bool terminal_tail = search.terminal_tail;
    const bool debug_repair = search.debug_repair;
    const size_t label_index = position.label;
    const GapStep &step = search.steps[label_index];
    const auto trace_from =
        repairNode(step.tile->coord, CB_NODE_DST, step.dst);
    if (!pnr::InputRepairBudget::expand())
        return SearchStep::stop;

    const bool local_search = position.nearby_start_depth >= 0;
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
    if (!step.tile->cb_type)
        return SearchStep::stop;
    // Check a reached boundary before the label ceiling. Grounding at
    // the current terminal Tile needs no additional inter-tile label.
    auto &type = *step.tile->cb_type;
    type.ensureDerivedMasks();
    // Only departures from this Tile can use its SRCs and JOINTs.
    // A return through a different DST can use its remaining resources.
    const auto [x, y] = step.tile->coord;
    const auto claim = [&](NodeMask &mask, CBNodeNameType kind, int node)
    {
        if (node >= 0)
        {
            mask.setBit(node);
            traceRepairDecision("gap_claim", trace_from, repairNode(step.tile->coord, kind, node),
                                "used_by_path");
        }
    };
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
        claim(limits.used_locals, CB_NODE_LOCAL, previous.local_relay);
        claim(limits.used_sources, CB_NODE_SRC, w.jump);
        claim(limits.used_joints, CB_NODE_JOINT, w.joint);
        claim(limits.used_joints, CB_NODE_JOINT, w.joint2);
        for (const auto &relay : previous.bridges)
            claim(relay.type == CB_NODE_LOCAL ? limits.used_locals : limits.used_joints,
                  relay.type, relay.node);
    }

    if (step.tile == finish && search.terminal_dsts.testBit(step.dst))
    {
        const auto accept = [&](int joint, int joint2, int relay)
        {
            search.grounding.from = search.grounding.to = finish->coord;
            search.grounding.pos = 1;
            search.grounding.local = step.dst;
            search.grounding.joint = joint;
            search.grounding.joint2 = joint2;
            search.grounding.owns_dst = label_index != 0;
            search.terminal_relay = relay;
            search.reached = label_index;
        };
        // Record the terminal switches so the bridge can retain the exact SRC or LOCAL.
        // Called by enterGap() when a candidate DST reaches the sink-side boundary.
        const auto accept_typed = [&](std::span<const pnr::CrossbarBridge> bridges)
        {
            search.typed_grounding.clear();
            CBNodeNameType kind = CB_NODE_DST;
            int node = step.dst;
            for (const auto &bridge : bridges)
            {
                search.typed_grounding.push_back(
                    gapEdge(gap.to, kind, node, gap.to, bridge.type, bridge.node));
                kind = bridge.type;
                node = bridge.node;
            }
            search.typed_grounding.push_back(gapEdge(gap.to, kind, node, gap.to, CB_NODE_SRC, gap.to_node));
            search.typed_grounding.front().owns_from = label_index != 0;
            search.typed_grounding.back().owns_dst = false;
            search.reached = label_index;
        };
        // Record the exact Crossbar arcs of a longer chain to the retained SRC.
        // Called by enterGap() for free and same-source terminal paths.
        // Each relay has its own typed arc and ownership bit.
        if (terminal_tail)
        {
            const auto path = pnr::localSearch(type, pnr::LocalSearchDirection::input,
                gap.to_node, step.dst, step.tile->cb.joint_busy.nodes | limits.used_joints |
                    reserved_terminal_joints | step.tile->cb.joint_dst_deadend.nodes);
            if (path)
                accept(path->joint, path->joint2, -1);
            else if (visitGapGrounding(*finish, gap.to_node, reserved_terminal_joints, limits,
                         [&](int dst) { return dst == step.dst; },
                         [&](const pnr::TypedGroundingPath &path)
                         {
                             pnr::Docking::appendLocalEndpointEdges(path, pnr::LocalSearchDirection::input,
                                                                    search.typed_grounding);
                             return SearchStep::done;
                         }))
            {
                search.typed_grounding.front().owns_from = label_index != 0;
                search.typed_grounding.back().owns_dst = false;
                search.reached = label_index;
            }

            else
                search.typed_grounding.clear();
        }
        else if (search.shared_sink_approach)
        {
            SharedRepairEdges shared;
            collectSharedRepairEdges(*finish, step.dst, search.binding, shared);
            const auto existing = shared.find(gap.to_node);
            if (existing != shared.end())
            {
                const auto &edge = existing->second;
                if (!limits.used_sources.testBit(gap.to_node) && !limits.used_joints.testBit(edge.joint) &&
                    !limits.used_joints.testBit(edge.joint2) && !limits.used_locals.testBit(edge.local) &&
                    !usesActiveGapBridge(edge.bridges, limits))
                {
                    if (edge.bridges.empty())
                        accept(edge.joint, edge.joint2, edge.local);
                    else
                        accept_typed(edge.bridges);
                }
            }
        }
        else
            pnr::fastSearch(*step.tile, step.dst, limits, [&](pnr::CrossbarExit exit)
            {
                if (exit.bridges.empty())
                    accept(exit.joint, exit.joint2, exit.local);
                else
                    accept_typed(exit.bridges);
                return true;
            }, gap.to_node, /*retained_src=*/true);
        if (search.reached >= 0)
            return SearchStep::done;
        if (!pnr::RouteTileVisit::available(step.tile))
            return SearchStep::stop;
    }

    // A marked incoming jump permits only completion in this Tile.
    if (step.parent >= 0 && step.edge.jump >= 0)
    {
        const auto *previous = Device::current().getTile(
            step.edge.from.x, step.edge.from.y);
        if (previous &&
            previous->cb.src_deadend.nodes.testBit(step.edge.jump))
            return SearchStep::stop;
    }

    if (search.steps.size() >= search.label_limit)
    {
        timer.add(RepairCounter::gap_limit);
        return SearchStep::stop;
    }
    if (step.depth >= max_hops)
        return SearchStep::stop;

    if (step.tile->cb.dst_busy.nodes.testBit(step.dst) && step.tile->cb.src_busy.nodes != NodeMask{})
    {
        collectSharedRepairEdges(*step.tile, step.dst, search.binding, limits.shared_jumps);
        std::erase_if(limits.shared_jumps, [&](const auto &entry)
        {
            const auto &[src, edge] = entry;
            if (!step.tile->cb.src_busy.nodes.testBit(src) ||
                limits.used_joints.testBit(edge.joint) || limits.used_joints.testBit(edge.joint2) ||
                limits.used_locals.testBit(edge.local) || usesActiveGapBridge(edge.bridges, limits))
                return true;
            limits.shared_sources.setBit(src);
            return false;
        });
    }

    return SearchStep::expand;
}
// Check the terminal and compute the available Crossbar exits for this GAP frame.
// Called by RouteRepair::searchGap().

// Record an eligible physical hop while preserving the source tree's existing leases.
// Called by RouteRepair::searchGap().
std::optional<size_t> RouteRepair::visitGapHop(GapSearch &search, const pnr::SearchPosition &position,
                                              const pnr::CrossbarSearchLimits &limits,
                                              pnr::CrossbarExit exit, const TileJumpTarget &target)
{
    auto &tile = position.tile;
    const auto &type = *tile.cb_type;
    auto &timer = search.timer;
    const auto &binding = search.binding;
    const int src = exit.src;
    const auto trace_from = repairNode(tile.coord, CB_NODE_DST, position.dst);
    const auto trace_src = repairNode(tile.coord, CB_NODE_SRC, src);
    const auto reject = [&](std::string_view reason)
    {
        traceRepairDecision("gap_exit", trace_from, trace_src, reason);
    };
    timer.add(RepairCounter::gap_edges);

    if (search.debug_repair)
        std::fprintf(stderr, "REPAIR src=%d busy=%d target=(%d,%d)/DST%d\n",
                     src, tile.cb.src_busy.nodes.testBit(src), target.tile->coord.x,
                     target.tile->coord.y, target.dst_node);
    if (tile.cb.src_deadend.nodes.testBit(src) && target.tile != &search.finish)
    {
        reject("persistent_src_deadend");
        return std::nullopt;
    }

    // A prior repair may already have restored a common portion of
    // this tree. Reuse only that exact same-source DST->SRC->DST
    // fragment, never a foreign lease or another incoming
    // connection to this SRC.
    const SharedRepairEdge *shared_edge = nullptr;
    if (tile.cb.src_busy.nodes.testBit(src))
    {
        timer.add(RepairCounter::shared_edge_checks);
        const auto [first, last] = limits.shared_jumps.equal_range(src);
        const auto exact = std::find_if(first, last, [&](const auto &entry)
        {
            return sameCoord(entry.second.to, target.tile->coord) && entry.second.dst == target.dst_node;
        });
        if (exact != last)
            shared_edge = &exact->second;

        if (!shared_edge)
        {
            timer.add(RepairCounter::gap_busy_src);
            reject("busy_src_no_shared_edge");
            return std::nullopt;
        }

        if (search.debug_repair)
            std::fprintf(
                stderr, "REPAIR verify_shared_src=(%d,%d)/%d\n",
                tile.coord.x, tile.coord.y, src);
        timer.add(RepairCounter::owner_checks);
        const bool same_tree = search.owner_queries.allMatch(
            tile, CB_NODE_SRC, src,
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
            return std::nullopt;
        }

    }

    if (shared_edge)
    {
        exit.joint = shared_edge->joint;
        exit.joint2 = shared_edge->joint2;
        exit.local = shared_edge->local;
        exit.bridges = shared_edge->bridges;
    }

    if (exit.local >= 0)
        traceRepairDecision("gap_relay", trace_from, repairNode(tile.coord, CB_NODE_LOCAL, exit.local), "eligible");
    reject("exit_eligible");
    const auto trace_dst = repairNode(target.tile->coord, CB_NODE_DST, target.dst_node);
    if (!shared_edge && target.tile->cb.dst_busy.nodes.testBit(target.dst_node))
    {
        timer.add(RepairCounter::gap_busy_dst);
        traceRepairDecision("gap_jump", trace_src, trace_dst, "busy_dst");
        return std::nullopt;
    }

    const auto key = std::tuple{target.tile->coord.x, target.tile->coord.y, target.dst_node};
    if (!search.path_departures.try_emplace(key, 0).second)
    {
        timer.add(RepairCounter::gap_seen);
        traceRepairDecision("gap_jump", trace_src, trace_dst, "prefix_dst");
        return std::nullopt;
    }

    Wire wire;
    wire.from = tile.coord;
    wire.to = target.tile->coord;
    wire.pos = 1;
    wire.local = position.dst;
    wire.jump = src;
    wire.dst = target.dst_node;
    wire.route_jump = target.jump_node;
    wire.joint = exit.joint;
    wire.joint2 = exit.joint2;
    wire.shared = shared_edge != nullptr;
    wire.owns_dst = position.depth != 0;
    if (const auto *name = type.nodeName(CB_NODE_DST, position.dst))
        wire.from_wire_name = *name;
    if (const auto *name = type.nodeName(CB_NODE_SRC, src))
        wire.src_wire_name = *name;
    wire.dst_wire_name = target.dst_wire;
    const size_t child = search.steps.size();
    search.steps.push_back({target.tile, target.dst_node, static_cast<int>(position.label),
                            position.depth + 1, wire, exit.local, std::move(exit.bridges)});
    search.path_departures.at({tile.coord.x, tile.coord.y, position.dst}) = child;
    timer.add(RepairCounter::gap_labels);
    traceRepairDecision("gap_jump", trace_src, trace_dst, "descend");
    return child;
}
// Verify the exact landing and lease owners, then append a proven GAP hop to the recursive path.
// Called by RouteRepair::searchGap().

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
#include "RouteFanouts.h"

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

// Reuse a source-connected branch that can enter another mapped sink input.
// Called by RouteDesign::repairTaskGapsImpl(), RouteDesign::routeFanoutConnection() and reuseCompletedMovedInput().
bool attachSharedDestinationLocalFanout(
    RouteDesign::RouteTask &task,
    const RouteDesign::FanoutBranchIndex &branch_index,
    const std::vector<Tile *> &to_route_tiles)
{
    using namespace route_detail;

    // Complete a fanout at an endpoint already reached by the same source tree.
    // Reuse either its exact local or its terminal dst/joints and lease only a
    // new local.
    if (!task.net || !task.to || !task.to->tile.peer)
    {
        return false;
    }

    for (Tile *to_route_tile : to_route_tiles)
    {
        if (!to_route_tile)
        {
            continue;
        }

        NodeMask pin_nodes =
            routeTileInputNodes(*to_route_tile, *task.to, task.to_port);
        if (pin_nodes == NodeMask{})
        {
            continue;
        }

        auto endpoints = branch_index.endpoints_by_tile.find(to_route_tile);
        if (endpoints == branch_index.endpoints_by_tile.end())
        {
            continue;
        }

        for (const RouteDesign::FanoutEndpointIndexEntry &endpoint :
             endpoints->second)
        {
            if (!endpoint.owner ||
                endpoint.route_index >= endpoint.owner->wires.size())
            {
                continue;
            }

            const std::vector<Wire> &base =
                endpoint.owner->wires[endpoint.route_index];
            if (endpoint.fragment_index >= base.size())
            {
                continue;
            }

            const size_t fragment_index = endpoint.fragment_index;
            const Wire &fragment = base[fragment_index];
            if (fragment.type != Wire::WIRE_TILE_PIN ||
                !sameCoord(fragment.from, to_route_tile->coord) ||
                !sameCoord(fragment.to, to_route_tile->coord))
            {
                continue;
            }

            int selected_pin = -1;
            size_t shared_end = fragment_index;
            Wire numeric_terminal;
            bool append_numeric_terminal = false;
            bool maps_to_target =
                (pin_nodes & (NodeMask{0, 1} << fragment.local)) != NodeMask{};
            bool has_foreign_owner = false;
            if (maps_to_target)
            {
                std::vector<NetRouteRef> owners = findNetOwnersByNode(
                    *to_route_tile, fpga::CB_NODE_LOCAL, fragment.local, false);
                has_foreign_owner = std::any_of(
                    owners.begin(), owners.end(),
                    [&](const NetRouteRef &owner)
                    {
                        if (!owner.net ||
                            owner.binding_index >= owner.net->routes.size())
                        {
                            return false;
                        }

                        const rtl::NetRouteBinding &binding =
                            owner.net->routes[owner.binding_index];
                        return !samePhysicalSource(binding.from,
                                                   binding.from_port, task.from,
                                                   task.from_port);
                    });
            }

            bool reuse_exact_local = pnr::fanoutMayReuseExactLocal(
                maps_to_target, has_foreign_owner);
            if (reuse_exact_local)
            {
                selected_pin = fragment.local;
            }

            else if (fragment_index > 0 && to_route_tile->cb_type)
            {
                const Wire &terminal = base[fragment_index - 1];
                bool terminal_on_target =
                    terminal.type == Wire::WIRE_CROSSBAR && terminal.jump < 0 &&
                    terminal.local >= 0 &&
                    sameCoord(terminal.from, to_route_tile->coord) &&
                    sameCoord(terminal.to, to_route_tile->coord);
                if (terminal_on_target)
                {
                    pin_nodes.for_each_set_bit(
                        [&](int pin)
                        {
                            NodeMask pin_bit = NodeMask{0, 1} << pin;
                            if (to_route_tile->isPinNodeLeased(pin) ||
                                (to_route_tile->cb.local_busy.nodes & pin_bit) !=
                                    NodeMask{})
                            {
                                return false;
                            }

                            const bool shares_terminal = localSearch(
                                *to_route_tile->cb_type, LocalSearchDirection::input,
                                pin, terminal.local, {}, [&](LocalPath entry)
                                {
                                    return entry.joint == terminal.joint &&
                                           entry.joint2 == terminal.joint2;
                                });
                            if (shares_terminal)
                            {
                                selected_pin = pin;
                                return true;
                            }

                            return false;
                        });
                }

                // A numeric repair can end in an arbitrary JOINT chain. Reuse
                // its connected prefix up to the node feeding the new pin, not
                // its old pin.
                if (selected_pin < 0 && terminal.type == Wire::WIRE_ROUTE_EDGE)
                {
                    for (size_t end = fragment_index;
                         end > 0 && selected_pin < 0; --end)
                    {
                        const Wire &edge = base[end - 1];
                        if (edge.type != Wire::WIRE_ROUTE_EDGE ||
                            !sameCoord(edge.from, to_route_tile->coord) ||
                            !sameCoord(edge.to, to_route_tile->coord))
                            break;
                        const int node = edge.from_node;
                        if (node < 0 || node >= CB_MAX_NODES)
                            continue;
                        const auto kind = static_cast<fpga::CBNodeNameType>(
                            edge.from_node_type);
                        const CBType &cb = *to_route_tile->cb_type;
                        NodeMask reachable;
                        if (kind == fpga::CB_NODE_DST)
                            reachable = cb.dst_local.get(node).nodes;
                        else if (kind == fpga::CB_NODE_JOINT)
                            reachable = cb.joint_local.get(node).nodes;
                        else if (kind == fpga::CB_NODE_LOCAL)
                            reachable = cb.local_local.get(node).nodes;
                        else
                            continue;
                        NodeMask free_pins =
                            reachable & pin_nodes &
                            ~to_route_tile->cb.local_busy.nodes &
                            ~to_route_tile->pin_state.leased_nodes;
                        if (free_pins == NodeMask{} ||
                            !fpga::congestionNodeMask(to_route_tile->cb, kind)
                                 .testBit(node))
                            continue;
                        // Never borrow a detached tail or a node driven by
                        // another signal.
                        if (std::any_of(base.begin(), base.begin() + end - 1,
                                        [](const Wire &w)
                                        { return w.type == Wire::WIRE_GAP; }))
                            continue;
                        const auto owners = findNetOwnersByNode(
                            *to_route_tile, kind, node, false);
                        if (owners.empty() ||
                            std::any_of(
                                owners.begin(), owners.end(),
                                [&](const NetRouteRef &owner)
                                {
                                    if (!owner.net ||
                                        owner.binding_index >=
                                            owner.net->routes.size())
                                        return true;
                                    const auto &binding =
                                        owner.net->routes[owner.binding_index];
                                    return !samePhysicalSource(
                                        binding.from, binding.from_port,
                                        task.from, task.from_port);
                                }))
                            continue;
                        selected_pin = free_pins.firstSetBit();
                        shared_end = end - 1;
                        append_numeric_terminal = true;
                        numeric_terminal.type = Wire::WIRE_ROUTE_EDGE;
                        numeric_terminal.from = numeric_terminal.to =
                            to_route_tile->coord;
                        numeric_terminal.from_node_type = kind;
                        numeric_terminal.from_node = node;
                        numeric_terminal.to_node_type = fpga::CB_NODE_LOCAL;
                        numeric_terminal.to_node = selected_pin;
                        if (const auto *name = cb.nodeName(kind, node))
                            numeric_terminal.from_wire_name = *name;
                        if (const auto *name =
                                cb.nodeName(fpga::CB_NODE_LOCAL, selected_pin))
                            numeric_terminal.dst_wire_name = *name;
                    }

                }

            }

            if (selected_pin < 0)
            {
                continue;
            }

            std::vector<Wire> shared_route(
                base.begin(),
                base.begin() + static_cast<std::ptrdiff_t>(shared_end));
            if (!routeHasFabricFragments(&shared_route))
            {
                continue;
            }

            for (Wire &shared_fragment : shared_route)
            {
                shared_fragment.shared = true;
            }

            if (!reuse_exact_local)
            {
                if (!to_route_tile->leasePinNode(selected_pin))
                {
                    continue;
                }

                to_route_tile->cb.local_busy.nodes |= NodeMask{0, 1} << selected_pin;
                // This branch shares the terminal dst/joints and must not
                // release them.
                if (!append_numeric_terminal)
                    shared_route.back().owns_dst = false;
            }

            if (append_numeric_terminal)
                shared_route.push_back(std::move(numeric_terminal));
            Wire pin;
            pin.from = to_route_tile->coord;
            pin.to = to_route_tile->coord;
            pin.local = selected_pin;
            pin.shared = reuse_exact_local;
            fillTilePinEndpoint(pin, *task.to, task.to_port,
                                   fpga::TILE_PIN_INPUT);
            shared_route.push_back(std::move(pin));
            task.to->wires.emplace_back(std::move(shared_route));
            size_t binding_index = fpga::attachNetRoute(
                *task.net, *task.to, task.to->wires.size() - 1, task.from,
                task.to, task.from_port, task.to_port, task.net_name);
            fpga::registerNetRouteTiles(*task.net, task.to->wires.back(),
                                        binding_index);
            PNR_LOG3("ROUT",
                     "routeFanoutTask shared terminal reuse: net='{}', "
                     "tile=({},{}), local={}, exact_local={}",
                     task.net_name, to_route_tile->coord.x,
                     to_route_tile->coord.y, selected_pin, reuse_exact_local);
            return true;
        }

    }

    return false;
}

// Borrow an exact Grounding path already owned by the same physical source.
// Called by RouteDesign::sinkMoving() for a reached candidate at a leased input.
std::vector<Wire> route_detail::borrowCompleteRepairTerminal(
    const RouteDesign::RouteTask &task, Tile &tile, int dst, int pin,
    absl::FunctionRef<bool(rtl::Inst *)> moved_endpoint)
{
    std::vector<Wire> borrowed;
    if (!tile.cb_type || !tile.isPinNodeLeased(pin))
        return borrowed;
    auto owner_matches = [&](const fpga::NetRouteRef &owner)
    {
        if (!owner.net ||
            owner.binding_index >= owner.net->routes.size())
            return false;
        auto &binding = owner.net->routes[owner.binding_index];
        const auto *route = fpga::routeBindingStorage(binding);
        return samePhysicalSource(binding.from, binding.from_port,
                                  task.from,
                                  task.from_port) &&
               !moved_endpoint(binding.from) &&
               !moved_endpoint(binding.to) && route &&
               routeIsComplete(*route);
    };

    auto leased_by_source = [&](fpga::CBNodeNameType type, int node)
    {
        return node >= 0 && node < CB_MAX_NODES &&
               fpga::congestionNodeMask(tile.cb, type).testBit(node) &&
               fpga::allNetOwnersMatch(tile, type, node, owner_matches,
                                       false);
    };

    if (!leased_by_source(fpga::CB_NODE_DST, dst) ||
        !leased_by_source(fpga::CB_NODE_LOCAL, pin))
        return borrowed;
    const auto owners = fpga::findNetOwnersByNode(
        tile, fpga::CB_NODE_LOCAL, pin, false);
    for (const auto &owner : owners)
    {
        if (!owner_matches(owner))
            return std::vector<Wire>{};
        auto &binding = owner.net->routes[owner.binding_index];
        const auto *route = fpga::routeBindingStorage(binding);
        if (route->size() < 3)
            return std::vector<Wire>{};
        const Wire &last = route->back();
        if (last.type != Wire::WIRE_TILE_PIN ||
            last.endpoint().pin_dir != fpga::TILE_PIN_INPUT || last.local != pin ||
            !sameCoord(last.to, tile.coord))
            return std::vector<Wire>{};
        size_t start = route->size() - 2;
        const Wire &terminal = (*route)[start];
        if (terminal.type == Wire::WIRE_CROSSBAR)
        {
            if (terminal.jump >= 0 || terminal.local != dst ||
                !sameCoord(terminal.from, tile.coord) ||
                !sameCoord(terminal.to, tile.coord))
                return std::vector<Wire>{};
            bool mapped = false;
            for (const auto &entry : pnr::localSearchEntries(*(tile.cb_type), pin))
                mapped |= entry.dst == dst &&
                          entry.joint == terminal.joint &&
                          entry.joint2 == terminal.joint2;
            if (!mapped ||
                (terminal.joint >= 0 &&
                 !leased_by_source(fpga::CB_NODE_JOINT,
                                   terminal.joint)) ||
                (terminal.joint2 >= 0 &&
                 !leased_by_source(fpga::CB_NODE_JOINT,
                                   terminal.joint2)))
                return std::vector<Wire>{};
        }

        else if (terminal.type == Wire::WIRE_ROUTE_EDGE)
        {
            if (terminal.to_node_type != fpga::CB_NODE_LOCAL ||
                terminal.to_node != pin ||
                !sameCoord(terminal.to, tile.coord))
                return std::vector<Wire>{};
            while ((*route)[start].from_node_type != fpga::CB_NODE_DST)
            {
                if (start == 0 ||
                    (*route)[start - 1].type != Wire::WIRE_ROUTE_EDGE ||
                    !sameCoord((*route)[start - 1].to,
                               (*route)[start].from) ||
                    (*route)[start - 1].to_node_type !=
                        (*route)[start].from_node_type ||
                    (*route)[start - 1].to_node !=
                        (*route)[start].from_node)
                    return std::vector<Wire>{};
                --start;
            }

            if ((*route)[start].from_node != dst ||
                !sameCoord((*route)[start].from, tile.coord))
                return std::vector<Wire>{};
            for (size_t i = start; i + 1 < route->size(); ++i)
                if ((*route)[i].type != Wire::WIRE_ROUTE_EDGE ||
                    (i > start && (*route)[i].from_node_type !=
                                      fpga::CB_NODE_JOINT) ||
                    (i + 2 < route->size() &&
                     (*route)[i].to_node_type != fpga::CB_NODE_JOINT) ||
                    (i + 2 == route->size() &&
                     (*route)[i].to_node_type != fpga::CB_NODE_LOCAL) ||
                    !sameCoord((*route)[i].from, tile.coord) ||
                    !sameCoord((*route)[i].to, tile.coord) ||
                    !numericRouteEdgeExists((*route)[i]) ||
                    !leased_by_source(static_cast<fpga::CBNodeNameType>(
                                          (*route)[i].to_node_type),
                                      (*route)[i].to_node))
                    return std::vector<Wire>{};
        }

        else
        {
            return std::vector<Wire>{};
        }

        if (start == 0)
            return std::vector<Wire>{};
        const Wire &prefix_end = (*route)[start - 1];
        const bool connected =
            (prefix_end.type == Wire::WIRE_CROSSBAR &&
             prefix_end.jump >= 0 && prefix_end.dst == dst &&
             sameCoord(prefix_end.to, tile.coord)) ||
            (prefix_end.type == Wire::WIRE_ROUTE_EDGE &&
             prefix_end.to_node_type == fpga::CB_NODE_DST &&
             prefix_end.to_node == dst &&
             sameCoord(prefix_end.to, tile.coord));
        if (!connected)
            return std::vector<Wire>{};
        if (borrowed.empty())
        {
            borrowed.assign(route->begin() +
                                static_cast<std::ptrdiff_t>(start),
                            route->end() - 1);
            Wire endpoint;
            endpoint.from = endpoint.to = tile.coord;
            endpoint.local = pin;
            fillTilePinEndpoint(endpoint, *task.to,
                                   task.to_port,
                                   fpga::TILE_PIN_INPUT);
            borrowed.push_back(std::move(endpoint));
            for (Wire &wire : borrowed)
            {
                wire.shared = true;
                wire.owns_dst = false;
                wire.owns_landing = false;
            }

        }

    }

    return borrowed;
}

// Attach a moved input to a complete route from the same driver at its mapped LOCAL.
// Called by RouteDesign::repairMovedConnection().
static bool reuseCompletedMovedInput(RouteDesign::RouteTask &task)
{
    if (!task.net || !task.from || !task.to || !task.to->tile.peer)
        return false;
    const auto found = task.net->findRouteBinding(
        task.from, task.to, task.from_port, task.to_port, task.net_name);
    if (found.index < task.net->routes.size())
    {
        const auto *stored = fpga::routeBindingStorage(task.net->routes[found.index]);
        if (stored && fpga::isRouteComplete(*stored))
            return false;
    }

    const auto targets = route_detail::routeTileCandidates(*task.to, task.to_port, false);
    RouteDesign::FanoutBranchIndex completed_input;
    for (Tile *tile : targets)
    {
        if (!tile)
            continue;
        const NodeMask occupied =
            route_detail::routeTileInputNodes(*tile, *task.to, task.to_port) &
            (tile->pin_state.leased_nodes | tile->cb.local_busy.nodes);
        occupied.for_each_set_bit(
            [&](int pin)
            {
                for (const auto &owner :
                     fpga::findNetOwnersByNode(*tile, fpga::CB_NODE_LOCAL, pin))
                {
                    if (!owner.net ||
                        owner.binding_index >= owner.net->routes.size())
                        continue;
                    auto &binding = owner.net->routes[owner.binding_index];
                    const auto *base = fpga::routeBindingStorage(binding);
                    if (!samePhysicalSource(binding.from, binding.from_port,
                                            task.from, task.from_port) ||
                        !base || base->size() < 2 || !fpga::isRouteComplete(*base) ||
                        base->back().type != Wire::WIRE_TILE_PIN ||
                        base->back().local != pin ||
                        !sameCoord(base->back().from, tile->coord))
                        continue;
                    completed_input.endpoints_by_tile[tile].push_back(
                        RouteDesign::FanoutEndpointIndexEntry{
                            binding.owner, binding.route_index,
                            base->size() - 1});
                }

                return false;
            });
    }

    return attachSharedDestinationLocalFanout(task, completed_input, targets);
}

// Repair an incident route in place by reusing its input or closing recorded GAPs.
// Called by RouteDesign::moveInputSources() and RouteDesign::rerouteMovedOutputs().
bool RouteDesign::repairMovedConnection(RouteTask &task)
{
    canonicalizeRouteTaskSource(task);
    if (routeTaskIsComplete(task))
        return true;
    if (!task.net || !task.from || !task.to || routeStageSearchCancelled())
        return false;

    task.fanout = sourceTreeHasCompleteExit(*task.from, task.from_port);
    if (reuseCompletedMovedInput(task))
    {
        task.search.clear();
        fanout_branch_indexes.clear();
        route_changed = route_progress = true;
        ++route_stats.completed;
        ++route_stats.new_completed;
        logRouteTaskDecision("moving.repair.reuse", task, "completed input LOCAL");
        return true;
    }

    const auto found = task.net->findRouteBinding(
        task.from, task.to, task.from_port, task.to_port, task.net_name);
    if (found.index >= task.net->routes.size())
        return false;
    const auto *route = fpga::routeBindingStorage(task.net->routes[found.index]);
    if (!route || !fpga::hasRouteGaps(*route))
        return false;
    route_detail::TaskCongestionDiagnostic diagnostic(*this, task, "repairMovedConnection");
    return repairTaskGaps(task, found.index);
}

// Repair recorded GAPs or release and requeue the failed net in the current stage.
// Used in 6.2_finish_retained_gap.cpp, fanout_complete_input.cpp, fanout_gap_replay.cpp and route_region_replay.cpp.
bool RouteDesign::repairTaskGaps(RouteTask &task, size_t binding_index,
                                 size_t max_states)
{
    BlockingRouteRepair repair(*this, task, moving_stage || moving_trunks_stage);
    const bool preserve_tree = repairKeepsSourceTree(task);
    const bool completed = repair.finish(repairTaskGapsImpl(task, binding_index, max_states, preserve_tree));
    if (!completed && (preserve_tree ||
        (!moving_stage && !moving_trunks_stage && moving_input_cells.empty())))
        queueRepairRestart(task);
    return completed;
}
// Close a retained GAP or queue the released binding when this stage can restart it.
// Called by repairMovedConnection(), routeNetTaskImpl(), routeFanoutConnection(), traceMovingConnection() and retained GAP fixtures.

bool RouteDesign::repairTaskGapsImpl(
    RouteTask &task, size_t binding_index, size_t max_states, bool blocking_cut)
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

    BackwardResolveIndex index;
    fpga::RepairIncomingSources incoming;
    const BackwardTraceIndex *prepared_trace = nullptr;
    if (fpga)
    {
        index = backwardDockingIndex(
            retained->back().from,
            std::max(fpga->size_width, fpga->size_height));
        if (index.shared_cache->trace.prepared)
            prepared_trace = &index.shared_cache->trace;
        incoming = [&](Coord at, fpga::CBNodeNameType kind, int node,
                       const fpga::RepairIncomingSourceVisitor &visit)
        {
            visitBackwardPhysicalSources(index, at, kind, node, visit);
        };
    }

    const std::function<bool()> cancelled = [&] { return routeStageSearchCancelled(); };
    fpga::RouteRepair gap_repair(*task.net, binding_index, cancelled, max_states, 200,
                                audit_failure, {}, incoming);
    const bool repaired = gap_repair.run(prepared_trace, blocking_cut &&
        route_progress_stage == route_detail::MOVING_DESTINATIONS_STAGE_INDEX);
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
// Close retained GAPs and record their boundaries when Repair exhausts its search.
// Called by repairTaskGaps() and repairCutRoute().

// Reconnect one invalidated binding while the requesting route stays leased.
// Called by RouteDesign::BlockingRouteRepair::finish(), with calls in 6.2_finish_retained_gap.cpp,
// and 5.4_repair_deadline_identifies_cut_connection.cpp.
bool RouteDesign::repairCutRoute(RouteTask &task, size_t binding_index,
                                 bool hard_failure)
{
    if (!task.net || !task.from || !task.to ||
        binding_index >= task.net->routes.size())
        return false;
    if (routeTaskIsComplete(task))
    {
        // Repairing a shared GAP can publish this sibling's bridge in the same call.
        task.search.clear();
        return true;
    }

    // Keep the requester live while repairing this binding. Any necessary
    // preemption belongs to this repair call and uses the same blocking order.
    BlockingRouteRepair repair(*this, task, hard_failure);
    route_stats.exhausted_coord = {-1, -1};
    route_stats.has_last_busy = route_stats.has_last_no_src = false;
    task.endpoints_prepared = true;

    bool completed = false;
    const auto *retained = fpga::routeBindingStorage(task.net->routes[binding_index]);
    if (retained && fpga::hasRouteGaps(*retained))
    {
        route_detail::TaskCongestionDiagnostic diagnostic(*this, task, __func__);
        completed = repairTaskGapsImpl(task, binding_index,
                                      fpga::DEFAULT_ROUTE_REPAIR_STATES, true);
    }

    completed = completed && routeTaskIsComplete(task);
    if (!completed)
        rememberRouteTaskFailure(task,
            findBoundRoute(task.net, task.from, task.to, task.from_port,
                           task.to_port, task.net_name));
    completed = repair.finish(completed);
    if (!completed)
        queueRepairRestart(task);
    return completed;
}
// Repair the exact cut GAP or release and requeue the affected route in the current stage.
// Called by BlockingRouteRepair::finish() and the retained-GAP fixtures.

bool RouteDesign::inFanoutRoutingStage() const
{
    return fanout_stage || route_progress_stage == route_detail::FANOUT_STAGE_INDEX ||
           route_progress_stage == route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
}
// Select the outer Fanouts stage even during nested driver moves.
// Called by Repair restart, failure reporting, routeNetTaskImpl(), routeFanoutConnection() and traceMovingConnection().

bool RouteDesign::repairKeepsSourceTree(const RouteTask &task) const
{
    if (inFanoutRoutingStage())
        return true;
    const bool moving_trunks = route_progress_stage == route_detail::MOVING_TRUNKS_STAGE_INDEX ||
        (route_progress_stage == std::numeric_limits<size_t>::max() && moving_trunks_stage);
    return moving_trunks && task.from && sourceTreeHasCompleteExit(*task.from, task.from_port);
}
// Preserve Fanouts trees and Moving Trunks trees with a completed exit on the cut driver's port.
// Called by repairTaskGaps(), queueRepairRestart(), BlockingRouteRepair::finish() and the placed and Moving trace entries.

bool RouteDesign::trimFailedFanout(const RouteTask &task)
{
    if (!task.net || task.net->distributed_source || !task.from || !task.to)
        return false;
    const auto binding = task.net->findRouteBinding(
        task.from, task.to, task.from_port, task.to_port, task.net_name);
    if (!fpga::unrouteFailedFanoutSuffix(*task.net, binding.index))
        return false;
    route_changed = true;
    fanout_branch_indexes.clear();
    return true;
}
// Release the failed binding's private suffix and invalidate cached branch points.
// Called by queueRepairRestart(), routeNetTaskImpl() and failRouting().

bool RouteDesign::queueRepairRestart(const RouteTask &task)
{
    if (!task.net || !task.from || task.net->distributed_source ||
        route_stage_failed || routeTaskIsComplete(task))
        return false;
    // A stage cancellation left an unresolved GAP for diagnostics. Only a
    // stage that can process the restart should release the retained tree.
    if (routeStageSearchCancelled() &&
        (route_stage_deadline_expired || route_stage_watchdog_expired))
        return false;
    const bool moving = moving_stage || moving_trunks_stage ||
        route_progress_stage == route_detail::MOVING_TRUNKS_STAGE_INDEX ||
        route_progress_stage == route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    if (repairKeepsSourceTree(task) &&
        (!moving || sourceTreeHasCompleteExit(*task.from, task.from_port)))
    {
        trimFailedFanout(task);
        if (repairRestartQueued(task))
            return true;
        RouteTask restart{.from = task.from, .to = task.to, .net = task.net,
                          .from_port = task.from_port, .to_port = task.to_port,
                          .net_name = task.net_name,
                          .fanout = sourceTreeHasCompleteExit(*task.from, task.from_port)};
        repair_restart_todo.push_back(std::move(restart));
        ++route_progress_remaining_tasks;
        route_progress = true;
        PNR_LOG("ROUT", "GAP repair failed: queued binding='{}' in stage='{}'",
                task.net_name, route_progress_stage_name);
        return true;
    }
    if (repairRestartQueued(task))
        return true;
    std::vector<RouteTask> routes;
    unrouteFailedRepair(*task.net, task.from, task.from_port, &routes);
    if (routes.empty() || route_stage_failed)
        return false;

    route_progress = true;
    PNR_LOG("ROUT", "GAP repair failed: released net='{}' for ordinary routing in stage='{}', bindings={}",
            task.net_name, route_progress_stage_name, routes.size());
    repair_restart_todo.insert(repair_restart_todo.end(),
                               std::make_move_iterator(routes.begin()), std::make_move_iterator(routes.end()));
    route_progress_remaining_tasks += routes.size();
    return true;
}
// Restart a failed Repair from a surviving driver tree, or release the physical net when it needs a new trunk.
// Called by repairTaskGaps(), repairCutRoute() and BlockingRouteRepair::finish().

} // namespace pnr
#endif
