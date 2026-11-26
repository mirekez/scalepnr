#include "Docking.h"
#include "FullSearch.h"
#include "RouteDiagnostic.h"
#include "RouteHelpers.h"
#include "Device.h"
#include "InputRepairBudget.h"
#include "RouteRepair.h"
#include "RoutePreemption.h"
#include "RouteSource.h"
#include "RouteTaskTiming.h"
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
#include <ctime>
#include <fstream>
#include <iomanip>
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

namespace pnr
{
namespace
{

constexpr int ROUTE_POS_SOURCE = 0;
constexpr int ROUTE_POS_TRANSIT = 1;
constexpr int ROUTE_POS_FORK = 2;

// One node or edge owned by its recursive call. Build a vector only when
// reporting a path through the existing public interfaces.
template <class T>
struct DockingPathLink
{
    T value;
    const DockingPathLink *parent;
    size_t size = parent ? parent->size + 1 : 1;

    void appendInOrder(std::vector<T> &path) const
    {
        if (parent)
            parent->appendInOrder(path);
        path.push_back(value);
    }

    template <class Match>
    bool contains(const Match &match) const
    {
        return match(value) || (parent && parent->contains(match));
    }

};

using Key = BackwardResolveKey;

using BackwardSource = BackwardResolveSource;

struct DockingOptions
{
    int max_depth = 5;
    int radius = fpga::GROUNDING_RADIUS;
    bool trace_backward_attempts = false;
    NodeMask reserved_terminal_joints{};
    BackwardResolveIndex *prebuilt_backward_index = nullptr;
    // Local coverage is tried separately before admitting outside predecessors.
    bool bounded_reverse = false;
    bool source_local = false;
    bool allow_takeoff_preemption = false;
    size_t *expansions_left = nullptr;

    bool stopped() const
    {
        return (expansions_left && *expansions_left == 0) ||
               InputRepairBudget::stopped();
    }

    bool expand() const
    {
        if (stopped() || !InputRepairBudget::expand())
            return false;
        if (expansions_left)
            --*expansions_left;
        return true;
    }
};

// One landing and the edge toward the sink, owned by the current call.
struct DockingHop
{
    fpga::Tile *tile;
    int dst;
    fpga::InternedString dst_wire;
    const DockingHop *toward_terminal = nullptr;
    fpga::Wire edge_to_terminal;
    std::span<const fpga::Wire> internal_edges;
    int depth = 0;

    bool contains(const fpga::Tile &candidate, int node) const
    {
        return (tile == &candidate && dst == node) ||
               (toward_terminal && toward_terminal->contains(candidate, node));
    }

    bool usesSource(const fpga::Tile &departure, int src) const
    {
        if (!toward_terminal)
            return false;
        const auto &edge = edge_to_terminal;
        const bool matches = tile == &departure &&
            (edge.type == fpga::Wire::WIRE_ROUTE_EDGE
                 ? edge.from_node_type == fpga::CB_NODE_SRC && edge.from_node == src
                 : edge.jump == src);
        return matches || toward_terminal->usesSource(departure, src);
    }

    unsigned tileVisits(const fpga::Tile &candidate) const
    {
        const unsigned entrance = tile == &candidate &&
                                  (!toward_terminal || toward_terminal->tile != tile);
        return entrance +
               (toward_terminal ? toward_terminal->tileVisits(candidate) : 0);
    }

    void appendSuffix(std::vector<fpga::Wire> &path) const
    {
        path.insert(path.end(), internal_edges.begin(), internal_edges.end());
        if (!toward_terminal)
            return;
        path.push_back(edge_to_terminal);
        toward_terminal->appendSuffix(path);
    }

    std::vector<fpga::Wire> suffix() const
    {
        std::vector<fpga::Wire> path;
        appendSuffix(path);
        markGraphArrivals(path);
        return path;
    }

};

std::array<fpga::Wire, 2> terminalWires(
    const fpga::Tile &tile, int pin, const fpga::CBType::TerminalEntry &entry)
{
    fpga::Wire enter;
    enter.from = enter.to = tile.coord;
    enter.local = entry.dst;
    enter.joint = entry.joint;
    enter.joint2 = entry.joint2;
    enter.pos = ROUTE_POS_TRANSIT;
    enter.dst_wire_name = dstName(tile, entry.dst);
    fpga::Wire endpoint;
    endpoint.type = fpga::Wire::WIRE_TILE_PIN;
    endpoint.from = endpoint.to = tile.coord;
    endpoint.local = pin;
    endpoint.pos = ROUTE_POS_TRANSIT;
    return {enter, endpoint};
}

fpga::Wire typedDockingEdge(const BackwardTerminalNode &from,
                            const BackwardTerminalNode &to)
{
    fpga::Wire edge;
    edge.type = fpga::Wire::WIRE_ROUTE_EDGE;
    edge.from = from.tile->coord;
    edge.to = to.tile->coord;
    edge.from_node_type = from.type;
    edge.from_node = from.node;
    edge.to_node_type = to.type;
    edge.to_node = to.node;
    return edge;
}

fpga::Wire dockingEdge(const BackwardSource &source, const DockingHop &landing,
                       int node, int joint, int joint2, int position,
                       const fpga::InternedString &node_wire)
{
    fpga::Wire edge;
    edge.from = source.tile->coord;
    edge.to = landing.tile->coord;
    edge.local = node;
    edge.jump = source.src;
    edge.route_jump = source.route_jump;
    edge.dst = landing.dst;
    edge.joint = joint;
    edge.joint2 = joint2;
    edge.pos = position;
    edge.from_wire_name = node_wire;
    edge.src_wire_name = srcWireName(
        *source.tile, position == ROUTE_POS_SOURCE ? fpga::CB_NODE_LOCAL
                                                  : fpga::CB_NODE_DST,
        node, source.src, joint, node_wire);
    edge.dst_wire_name = landing.dst_wire;
    return edge;
}

DockingBridgeBlocker dockingBlocker(const fpga::Wire &edge,
                                     const fpga::CBState &state,
                                     bool allow_existing_dst)
{
    DockingBridgeBlocker blocker;
    blocker.valid = true;
    blocker.tile = edge.from;
    blocker.dst = edge.local;
    blocker.src = edge.jump;
    blocker.joint = edge.joint;
    blocker.joint2 = edge.joint2;
    blocker.landing_tile = edge.to;
    blocker.landing_dst = edge.dst;
    blocker.dst_busy = !allow_existing_dst && state.dst_busy.jump.testBit(edge.local);
    blocker.src_busy = state.src_busy.jump.testBit(edge.jump);
    blocker.joint_busy = state.joint_busy.jump.testBit(edge.joint);
    blocker.joint2_busy = state.joint_busy.jump.testBit(edge.joint2);
    return blocker;
}

enum class GroundingPhase
{
    FreeTerminal,
    BlockedTerminal,
    BlockedTakeoff,
};

// Join a routed frontier to a sink through bounded forward and reverse searches.
// Used by dockGrounding and dockIOB.
DockingResult dockGroundingImpl(fpga::Tile &forward_tile, int forward_dst,
                                const std::string &forward_dst_wire,
                                fpga::Tile &target_tile, NodeMask pin_nodes,
                                const DockingOptions &options)
{
    DockingResult result;
    if (!forward_tile.cb_type || !target_tile.cb_type || forward_dst < 0 ||
        pin_nodes == NodeMask{})
        return result;

    BackwardResolveIndex local_index;
    auto *index = options.prebuilt_backward_index;
    const auto sources_for = [&](const DockingHop &node)
    {
        if (!index)
        {
            auto &device = fpga::Device::current();
            const fpga::Coord center =
                options.bounded_reverse
                    ? target_tile.coord
                    : fpga::Coord{device.size_width / 2, device.size_height / 2};
            const int radius = options.bounded_reverse
                                   ? options.radius
                                   : std::max(device.size_width, device.size_height);
            local_index = buildBackwardResolveIndex(device, center, radius);
            index = &local_index;
        }

        result.backward_mapping_scan_count = index->mapping_scan_count;
        result.backward_mapping_reaches_count = index->mapping_reaches_count;
        return resolveBackwardSources(
            *index, {node.tile->coord.x, node.tile->coord.y, node.dst},
            !options.bounded_reverse);
    };

    const auto remember = [&](const DockingHop &node, const char *reason)
    {
        if (!options.trace_backward_attempts)
            return;
        const auto *root = &node;
        const auto seed = [&](const auto &self, const DockingHop &hop) -> int
        {
            return hop.toward_terminal ? self(self, *hop.toward_terminal) : hop.dst;
        };

        result.backward_attempts.push_back({seed(seed, *root), reason, node.suffix()});
    };

    const auto same_boundary = [](const DockingBridgeBlocker &a,
                                  const DockingBridgeBlocker &b)
    {
        return a.tile == b.tile && a.dst == b.dst && a.src == b.src &&
               a.joint == b.joint && a.joint2 == b.joint2 &&
               a.landing_tile == b.landing_tile && a.landing_dst == b.landing_dst &&
               a.blocked_terminal == b.blocked_terminal;
    };

    const auto report_blocker = [&](DockingBridgeBlocker proof)
    {
        const auto recent = recentDockingEntries(result.blocked_bridges);
        const auto old = std::find_if(recent.begin(), recent.end(),
                                      [&](const auto &candidate)
                                      { return same_boundary(proof, candidate); });
        if (old == recent.end())
            result.blocked_bridges.push_back(std::move(proof));
        else if (!old->joins_frontiers && proof.joins_frontiers)
            *old = std::move(proof);
    };

    const auto finish = [&](const DockingHop &node, GroundingPhase phase,
                            const DockingBridgeBlocker *blocker, int blocker_depth)
    {
        if (phase == GroundingPhase::BlockedTakeoff && !blocker)
            return false;
        auto path = node.suffix();
        if (!combinatorialRouteVisitsValid(path))
            return false;
        remember(node, "meet");
        if (blocker)
        {
            DockingBridgeBlocker proof = *blocker;
            proof.joins_frontiers = true;
            proof.blocked_terminal = phase == GroundingPhase::BlockedTerminal;
            const auto split = path.begin() + (node.depth - blocker_depth);
            proof.forward_prefix.assign(path.begin(), split);
            proof.backward_suffix.assign(split, path.end());
            result.forward_frontier.push_back(
                {proof.tile, proof.dst, int(proof.forward_prefix.size())});
            report_blocker(std::move(proof));
            return false;
        }

        if (phase == GroundingPhase::BlockedTerminal)
        {
            const auto &terminal = path[path.size() - 2];
            result.blocked_terminal_reachable = true;
            result.blocked_dst = terminal.local;
            result.blocked_joint = terminal.joint;
            result.blocked_joint2 = terminal.joint2;
            result.blocked_pin = path.back().local;
            result.blocked_terminal_fragments = std::move(path);
            return true;
        }

        result.fragments = std::move(path);
        result.success = true;
        return true;
    };

    const auto admit_from = [&](const DockingHop &node,
                                const BackwardSource &source)
    {
        if (!source.tile || !source.tile->cb_type)
            return false;
        const bool in_forward_part = node.depth >= options.max_depth;
        if (in_forward_part &&
            !withinSearchWindow(node.tile->coord, target_tile.coord, options.radius))
            return false;
        return !(options.bounded_reverse || in_forward_part) ||
               withinSearchWindow(source.tile->coord, target_tile.coord, options.radius);
    };

    const auto try_anchor = [&](const DockingHop &node,
                                const std::vector<BackwardSource> &sources,
                                GroundingPhase phase,
                                const DockingBridgeBlocker *blocker, int blocker_depth)
    {
        return fullSearch(0, sources.size(), [&](size_t index)
        {
            const auto &source = sources[index];
            if (source.tile != &forward_tile ||
                !admit_from(node, source) || node.usesSource(forward_tile, source.src))
                return false;
            if (source.tile != node.tile &&
                node.tileVisits(*source.tile) >= COMBINATORIAL_TILE_VISIT_LIMIT)
            {
                ++result.tile_visit_reject_count;
                return false;
            }

            const auto kind = options.source_local ? fpga::CB_NODE_LOCAL
                                                   : fpga::CB_NODE_DST;
            int joint2 = -1;
            const int joint =
                selectJointToSrc(forward_tile, kind, forward_dst, source.src, &joint2);
            if (joint == -2 || (!options.source_local &&
                                node.contains(forward_tile, forward_dst)))
                return false;
            const int pos = options.source_local ? ROUTE_POS_SOURCE : ROUTE_POS_TRANSIT;
            const auto edge = dockingEdge(source, node, forward_dst, joint, joint2,
                                          pos, forward_dst_wire);
            const DockingHop start{&forward_tile, forward_dst, forward_dst_wire,
                                   &node, edge, {}, node.depth + 1};
            if (canUsePhysicalJump(forward_tile.cb, forward_dst, source.src,
                                   joint, joint2, true))
                return finish(start, phase, blocker, blocker_depth);
            if (!options.allow_takeoff_preemption || phase != GroundingPhase::FreeTerminal)
                return false;
            const auto cut = dockingBlocker(edge, forward_tile.cb, true);
            return finish(start, GroundingPhase::BlockedTakeoff, &cut, start.depth);
        });
    };

    // Check direct and one-relay attachments to the known anchor before
    // exploring longer branches. The relay is a local recursive hop frame.
    const auto try_nearby = [&](const DockingHop &root)
    {
        constexpr auto phase = GroundingPhase::FreeTerminal;
        if (!options.source_local && root.tile == &forward_tile &&
            root.dst == forward_dst)
            return finish(root, phase, nullptr, 0);
        if (options.max_depth == 0 || InputRepairBudget::stopped())
            return false;
        const auto *incoming = sources_for(root);
        if (!incoming)
            return false;
        if (try_anchor(root, *incoming, phase, nullptr, 0))
            return true;
        if (root.tile->cb.dst_deadend.jump.testBit(root.dst))
            return false;
        return fullSearch(0, incoming->size(), [&](size_t index)
        {
            const auto &source = (*incoming)[index];
            if (!admit_from(root, source))
                return false;
            auto &tile = *source.tile;
            tile.cb_type->ensureDerivedMasks();
            const auto &dsts = tile.cb_type->dsts_reaching_src.get(source.src).jump;
            return fullSearch(dsts, 0, CB_MAX_NODES, [&](int dst)
            {
                if (root.contains(tile, dst) ||
                    (!options.source_local && &tile == &forward_tile && dst == forward_dst))
                    return false;
                int joint2 = -1;
                const int joint =
                    selectJointToSrc(tile, fpga::CB_NODE_DST, dst, source.src, &joint2);
                if (joint == -2 ||
                    !canUsePhysicalJump(tile.cb, dst, source.src, joint, joint2))
                    return false;
                const auto name = dstName(tile, dst);
                const auto edge = dockingEdge(source, root, dst, joint, joint2,
                                              ROUTE_POS_TRANSIT, name);
                const DockingHop relay{&tile, dst, name, &root, edge, {}, 1};
                const auto *previous = sources_for(relay);
                if (!previous || !try_anchor(relay, *previous, phase, nullptr, 0))
                    return false;
                ++result.backward_push_count;
                return true;
            });
        });
    };

    const auto walk = [&](const auto &self, const DockingHop &node,
                          GroundingPhase phase, const DockingBridgeBlocker *blocker,
                          int blocker_depth) -> bool
    {
        if (!options.expand())
            return true;
        ++result.backward_pop_count;
        countRouteSearchExpansion(RouteSearchEngine::docking_backward);
        if (node.depth == 0)
        {
            const auto recent = recentDockingEntries(result.backward_frontier);
            if (std::none_of(recent.begin(), recent.end(), [&](const auto &item)
                { return item.coord == node.tile->coord && item.dst == node.dst; }))
                result.backward_frontier.push_back({node.tile->coord, node.dst, node.depth});
        }


        if (node.depth == 0 && !options.source_local &&
            node.tile == &forward_tile && node.dst == forward_dst &&
            finish(node, phase, blocker, blocker_depth))
            return true;
        if (node.depth >= 2 * options.max_depth)
        {
            remember(node, "depth_limit");
            return false;
        }

        const auto *sources = sources_for(node);
        if (!sources)
        {
            remember(node, "no_incoming");
            return false;
        }

        const bool marked = node.tile->cb.dst_deadend.jump.testBit(node.dst);

        if ((phase != GroundingPhase::FreeTerminal || node.depth > 1) &&
            try_anchor(node, *sources, phase, blocker, blocker_depth))
            return true;

        if (marked)
            return false;
        return fullSearch(0, sources->size(), [&](size_t index)
        {
            const auto &source = (*sources)[index];
            if (!admit_from(node, source))
                return false;
            auto &tile = *source.tile;
            if (node.usesSource(tile, source.src))
                return false;
            if (&tile != node.tile &&
                node.tileVisits(tile) >= COMBINATORIAL_TILE_VISIT_LIMIT)
            {
                ++result.tile_visit_reject_count;
                return false;
            }

            tile.cb_type->ensureDerivedMasks();
            const auto &dsts = tile.cb_type->dsts_reaching_src.get(source.src).jump;
            if (dsts == NodeMask{})
                ++result.backward_missing_prev_dst_count;
            return fullSearch(dsts, 0, CB_MAX_NODES, [&](int dst)
            {
                if (!options.source_local && &tile == &forward_tile && dst == forward_dst)
                    return false;
                if (node.contains(tile, dst))
                {
                    ++result.backward_seen_reject_count;
                    return false;
                }

                int joint2 = -1;
                const int joint = selectJointToSrc(tile, fpga::CB_NODE_DST, dst,
                                                  source.src, &joint2);
                if (joint == -2)
                    return false;
                const auto name = dstName(tile, dst);
                const auto edge = dockingEdge(source, node, dst, joint, joint2,
                                              ROUTE_POS_TRANSIT, name);
                const DockingHop next{&tile, dst, name, &node, edge, {}, node.depth + 1};
                if (!canUsePhysicalJump(tile.cb, dst, source.src, joint, joint2))
                {
                    ++result.backward_busy_reject_count;
                    remember(next, "busy_transit");
                    return false;
                }

                ++result.backward_push_count;
                return self(self, next, phase, blocker, blocker_depth);
            });
        });
    };

    const auto terminals = [&](GroundingPhase phase, bool nearby = false)
    {
        return fullSearch(pin_nodes, 0, CB_MAX_NODES, [&](int pin)
        {
            if (target_tile.isPinNodeLeased(pin))
                return false;
            const auto &entries = Docking::terminalEntries(*target_tile.cb_type, pin);
            return fullSearch(0, entries.size(), [&](size_t index)
            {
                const auto &entry = entries[index];
                const auto terminal = terminalWires(target_tile, pin, entry);
                const bool reserved =
                    options.reserved_terminal_joints.testBit(entry.joint) ||
                    options.reserved_terminal_joints.testBit(entry.joint2);
                const bool busy = reserved ||
                    !canLeaseIn(target_tile.cb, entry.dst, pin, entry.joint, entry.joint2);
                const bool usable = !busy;
                const DockingHop root{&target_tile, entry.dst,
                                      terminal.front().dst_wire_name, nullptr, {}, terminal};
                if (nearby)
                {
                    ++result.target_entry_count;
                    if (usable)
                        ++result.target_seed_count;
                    else if (busy)
                        ++result.target_busy_count;
                    remember(root, usable ? "seed" : "blocked_seed");
                }

                if (phase == GroundingPhase::BlockedTerminal ? (!busy || reserved) : !usable)
                    return false;
                if (nearby)
                {
                    if (!result.success)
                        try_nearby(root);
                    return false;
                }

                return walk(walk, root, phase, nullptr, 0);
            });
        });
    };

    // Follow the outgoing physical map from the anchor as well. A bounded
    // reverse index may omit an incoming edge that this direction can reach.
    using ForwardPath = DockingPathLink<fpga::Wire>;
    const auto forward = [&](const auto &self, fpga::Tile &tile, int dst,
                             const fpga::InternedString &wire_name,
                             const ForwardPath *path, GroundingPhase phase,
                             const DockingBridgeBlocker *blocker,
                             size_t blocker_offset, bool terminal_only) -> bool
    {
        if (!options.expand())
            return true;
        ++result.forward_pop_count;
        countRouteSearchExpansion(RouteSearchEngine::docking_forward);
        const size_t depth = path ? path->size : 0;
        const bool takeoff = options.source_local && !path;
        if (!takeoff && &tile == &target_tile &&
            fullSearch(pin_nodes, 0, CB_MAX_NODES, [&](int pin)
        {
            if (tile.isPinNodeLeased(pin))
                return false;
            const auto &entries = Docking::terminalEntries(*tile.cb_type, pin);
            return fullSearch(0, entries.size(), [&](size_t index)
            {
                const auto &entry = entries[index];
                if (entry.dst != dst ||
                    options.reserved_terminal_joints.testBit(entry.joint) ||
                    options.reserved_terminal_joints.testBit(entry.joint2))
                    return false;
                const auto terminal = terminalWires(tile, pin, entry);
                const bool first_landing = blocker && path && !path->parent;
                const bool busy = tile.cb.local_busy.local.testBit(pin) ||
                    (!first_landing && tile.cb.dst_busy.jump.testBit(dst)) ||
                    tile.cb.joint_busy.jump.testBit(entry.joint) ||
                    tile.cb.joint_busy.jump.testBit(entry.joint2);
                if (phase == GroundingPhase::BlockedTerminal ? !busy : busy)
                    return false;
                if (phase == GroundingPhase::BlockedTakeoff && !blocker)
                    return false;

                std::vector<fpga::Wire> route;
                if (path)
                    path->appendInOrder(route);
                route.insert(route.end(), terminal.begin(), terminal.end());
                if (!combinatorialRouteVisitsValid(route))
                    return false;
                if (blocker)
                {
                    auto proof = *blocker;
                    proof.joins_frontiers = true;
                    proof.blocked_terminal = phase == GroundingPhase::BlockedTerminal;
                    const auto split = route.begin() + blocker_offset;
                    proof.forward_prefix.assign(route.begin(), split);
                    proof.backward_suffix.assign(split, route.end());
                    report_blocker(std::move(proof));
                    return false;
                }

                if (phase == GroundingPhase::BlockedTerminal)
                {
                    result.blocked_terminal_reachable = true;
                    result.blocked_dst = dst;
                    result.blocked_pin = pin;
                    result.blocked_joint = entry.joint;
                    result.blocked_joint2 = entry.joint2;
                    result.blocked_terminal_fragments = std::move(route);
                }
                else
                {
                    result.success = true;
                    result.fragments = std::move(route);
                }

                return true;
            });
        }))
            return true;

        if (terminal_only || depth >= static_cast<size_t>(options.max_depth))
            return false;
        const auto kind = takeoff ? fpga::CB_NODE_LOCAL : fpga::CB_NODE_DST;
        const auto *srcs = Docking::srcNodes(*tile.cb_type, kind, dst);
        if (!srcs)
            return false;
        return fullSearch(0, srcs->size(), [&](size_t at)
        {
            const int src = (*srcs)[at];
            int joint2 = -1;
            const int joint = selectJointToSrc(tile, kind, dst, src, &joint2);
            if (joint == -2)
                return false;
            const bool marked = tile.cb.src_deadend.jump.testBit(src);
            const bool first_landing = blocker && path && !path->parent;
            const bool free_departure = canUsePhysicalJump(
                tile.cb, dst, src, joint, joint2, !path || first_landing);
            const auto targets = fpga::Device::current().resolveJumpTargets(tile, src);
            return fullSearch(0, targets.size(), [&](size_t to)
            {
                const auto &target = targets[to];
                if (!target.tile || !target.tile->cb_type || target.dst_node < 0 ||
                    !withinSearchWindow(target.tile->coord, target_tile.coord, options.radius) ||
                    (marked && target.tile != &target_tile))
                    return false;

                if ((!options.source_local && target.tile == &forward_tile &&
                     target.dst_node == forward_dst) ||
                    (path && path->contains([&](const fpga::Wire &edge)
                     { return edge.to == target.tile->coord && edge.dst == target.dst_node; })))
                {
                    ++result.backward_seen_reject_count;
                    return false;
                }

                if (target.tile != &tile)
                {
                    const auto visits = [&](const auto &count, const ForwardPath *hop) -> unsigned
                    {
                        if (!hop)
                            return target.tile == &forward_tile;
                        const auto &edge = hop->value;
                        return (edge.to == target.tile->coord && edge.from != edge.to) +
                               count(count, hop->parent);
                    };

                    if (visits(visits, path) >= COMBINATORIAL_TILE_VISIT_LIMIT)
                    {
                        ++result.tile_visit_reject_count;
                        return false;
                    }
                }

                if (path && path->contains([&](const fpga::Wire &edge)
                    { return edge.from == tile.coord && edge.jump == src; }))
                    return false;
                const DockingHop landing{target.tile, target.dst_node, target.dst_wire};
                const BackwardSource source{&tile, src, target.jump_node};
                const auto edge = dockingEdge(source, landing, dst, joint, joint2,
                                              takeoff ? ROUTE_POS_SOURCE : ROUTE_POS_TRANSIT,
                                              wire_name);
                const ForwardPath next{edge, path};
                const bool terminal_entry = target.tile == &target_tile &&
                    phase == GroundingPhase::BlockedTerminal;
                if (free_departure && (terminal_entry ||
                    !target.tile->cb.dst_busy.jump.testBit(target.dst_node)))
                {
                    ++result.forward_push_count;
                    return self(self, *target.tile, target.dst_node, target.dst_wire,
                                &next, phase, blocker, blocker_offset, marked);
                }

                if (path || !options.allow_takeoff_preemption ||
                    phase != GroundingPhase::BlockedTakeoff)
                    return false;
                const auto cut = dockingBlocker(edge, tile.cb, !path);
                return self(self, *target.tile, target.dst_node, target.dst_wire,
                            &next, phase, &cut, depth, marked);
            });
        });
    };

    const auto explore_forward = [&](GroundingPhase phase)
    {
        if (!withinSearchWindow(forward_tile.coord, target_tile.coord, options.radius) ||
            options.stopped())
            return;
        forward(forward, forward_tile, forward_dst, forward_dst_wire,
                nullptr, phase, nullptr, 0, false);
    };

    terminals(GroundingPhase::FreeTerminal, true);
    if (!result.success && !options.stopped())
        terminals(GroundingPhase::FreeTerminal);
    if (!result.success)
        explore_forward(GroundingPhase::FreeTerminal);
    if (!result.success && !options.stopped())
    {
        if (result.target_busy_count != 0)
        {
            terminals(GroundingPhase::BlockedTerminal);
            if (!result.blocked_terminal_reachable)
                explore_forward(GroundingPhase::BlockedTerminal);
        }

        if (options.allow_takeoff_preemption && result.blocked_bridges.empty())
            explore_forward(GroundingPhase::BlockedTakeoff);
    }

    return result;
}

// Inspect the precomputed incoming links in physical order for placement.
std::span<const BackwardResolveSource> indexedReverseLandings(
    const BackwardResolveIndex &index, fpga::Coord tile, int dst)
{
    const auto &trace = index.shared_cache ? index.shared_cache->trace : index.trace;
    const auto found = trace.hops.find({tile.x, tile.y, dst});
    return found == trace.hops.end() ? std::span<const BackwardResolveSource>{}
                                     : found->second.sources;
}

} // namespace

// Follow LOCAL/JOINT arcs inside one CB from a declared constant root.
// Used by RouteDesign's distributed LOCAL routing.
std::vector<DockingLocalNode> searchDockingLocalPath(
    fpga::Tile &tile, int target_local, const NodeMask &root_nodes,
    const std::function<bool(const DockingLocalNode &)> &available,
    size_t *root_count, size_t *visited_count)
{
    if (!tile.cb_type || target_local < 0 || target_local >= CB_MAX_NODES)
        return {};

    using Path = DockingPathLink<DockingLocalNode>;
    std::vector<DockingLocalNode> path;
    NodeMask explored_locals, explored_joints;
    const auto &cb = *tile.cb_type;
    const auto walk = [&](const auto &self, const Path &step) -> bool
    {
        if (visited_count)
            ++*visited_count;
        const auto &node = step.value;
        const bool local_node = node.type == fpga::CB_NODE_LOCAL;
        if (local_node && node.value == target_local)
        {
            step.appendInOrder(path);
            return true;
        }

        auto visit = [&](fpga::CBNodeNameType type, const NodeMask &nodes,
                         NodeMask &explored)
        {
            return fullSearch(nodes & ~explored, 0, CB_MAX_NODES, [&](int id)
            {
                if (explored.testBit(id))
                    return false;
                const DockingLocalNode next{type, id};
                if (!available(next))
                    return false;
                explored.setBit(id);
                return self(self, Path{next, &step});
            });
        };

        const auto &locals = local_node ? cb.local_local.get(node.value).local
                                        : cb.joint_local.get(node.value).local;
        const auto &joints = local_node ? cb.local_joint.get(node.value).joint
                                        : cb.joint_joint.get(node.value).joint;
        return visit(fpga::CB_NODE_LOCAL, locals, explored_locals) ||
               visit(fpga::CB_NODE_JOINT, joints, explored_joints);
    };

    if (root_count)
        root_nodes.for_each_set_bit([&](int)
        {
            ++*root_count;
            return false;
        });
    fullSearch(root_nodes, 0, CB_MAX_NODES, [&](int root)
    {
        if (explored_locals.testBit(root))
            return false;
        explored_locals.setBit(root);
        return walk(walk, Path{{fpga::CB_NODE_LOCAL, root}, nullptr});
    });
    return path;
}

// A reverse landing can host the driver if any linked Tile admits placement.
bool Docking::canPlaceAtReverseLanding(fpga::Tile &tile, int dst,
                                       const BackwardResolveIndex &index) const
{
    const auto incoming = indexedReverseLandings(index, tile.coord, dst);
    return std::ranges::any_of(incoming, [&](const auto &source)
    {
        return source.tile && canPlaceIn(*source.tile);
    });
}

// Record an occupied source only after Moving admitted its placement Tile.
void Docking::recordBackwardSourceBlock(BackwardTakeoffRoute &result,
                                        fpga::Tile &tile, int src) const
{
    retainBackwardBlocked(result, {{tile.coord, fpga::CB_NODE_SRC, src}});
}

// A blocked reverse DST matters only if its next Tile can host the driver.
void Docking::recordBackwardDstBlock(BackwardTakeoffRoute &result,
                                     fpga::Tile &tile, int dst,
                                     BackwardResolveIndex &index) const
{
    const auto incoming = indexedReverseLandings(index, tile.coord, dst);
    const auto source = std::ranges::find_if(incoming, [&](const auto &candidate)
    {
        return candidate.tile && canPlaceIn(*candidate.tile);
    });
    if (source == incoming.end())
        return;

    std::vector<fpga::RouteCutNode> cuts{{tile.coord, fpga::CB_NODE_DST, dst}};
    if (driverState(*source->tile).src_busy.jump.testBit(source->src))
        cuts.insert(cuts.begin(),
                    {source->tile->coord, fpga::CB_NODE_SRC, source->src});
    retainBackwardBlocked(result, cuts);
}

// Prepare immutable connectivity views before entering recursive tracing.
// FullSearch owns the vector construction; frames only borrow numeric indexes.
void Docking::prepareBackwardTrace(BackwardResolveIndex &index)
{
    auto &trace = index.shared_cache ? index.shared_cache->trace : index.trace;
    if (trace.prepared)
        return;
    const auto &incoming =
        index.shared_cache ? index.shared_cache->incoming : index.sources;
    trace.dst_directions.clear();
    for (const auto &[key, sources] : incoming)
    {
        auto known = trace.hops.find(key);
        if (known == trace.hops.end() ||
            known->second.sources.data() != sources.data() ||
            known->second.sources.size() != sources.size())
            trace.hops[key] =
                FullSearch::backwardHopChoices(sources, {key.x, key.y});
        const auto *target = fpga::Device::current().getTile(key.x, key.y);
        for (const auto &source : sources)
        {
            if (target && source.tile)
                trace
                    .dst_directions[target][fpga::CBType::hopDirectionIndex(
                        source.tile->coord - target->coord)]
                    .jump.setBit(key.dst);
            if (source.tile && source.tile->cb_type &&
                !trace.crossbars.contains(source.tile->cb_type))
                trace.crossbars.emplace(
                    source.tile->cb_type,
                    FullSearch::backwardMasks(*source.tile->cb_type));
        }

    }

    trace.prepared = true;
}

// Moving may cross an ineligible Tile without attempting cell placement.
// Traces also use this gate before admitting a marked endpoint jump.
bool Docking::canPlaceIn(fpga::Tile &tile) const
{
    return !placement_allowed || placement_allowed(tile);
}

bool Docking::canProbeSink(fpga::Tile &tile) const
{
    return sink && (inspect_ineligible_arrivals || canPlaceIn(tile));
}

// Reject an exitless CB outside a fixed sink's mapped Tiles.
// Forward tracing uses this before enumerating internal LOCAL/JOINT paths.
bool Docking::canContinueIn(const fpga::Tile &tile) const
{
    return terminal_tiles.empty() || !tile.cb_type ||
           !tile.cb_type->dst_by_src.values.empty() ||
           !tile.cb_type->local_by_local.values.empty() ||
           std::find(terminal_tiles.begin(), terminal_tiles.end(), &tile) !=
               terminal_tiles.end();
}

// A reserved input LOCAL may be visited only when this docking attempt can
// accept it as its own terminal.
bool Docking::hasLocalTerminal() const
{
    return static_cast<bool>(local_terminal);
}

bool Docking::canEnterReservedLocal(fpga::Tile &tile, int node) const
{
    return !inputLocalReserved(tile, node) || hasLocalTerminal();
}

bool Docking::blocksReservedTransit(fpga::Tile &tile, int node, bool root) const
{
    return !root && inputLocalReserved(tile, node);
}

// Accept a reached terminal from the correct node perspective. The trace has
// already rejected occupied arrivals before calling this method.
bool Docking::tryTerminal(fpga::Tile &tile, fpga::CBNodeNameType type, int node,
                          bool root_dst,
                          std::vector<fpga::Wire> &terminal) const
{
    if (type == fpga::CB_NODE_DST)
        return canProbeSink(tile) && sink(tile, node, root_dst, terminal);
    if (type != fpga::CB_NODE_LOCAL || !local_terminal ||
        tile.cb.local_busy.local.testBit(node) || tile.isPinNodeLeased(node))
        return false;
    return local_terminal(tile, node, terminal);
}

// Keep terminal enumeration and its result buffer inside Docking.
// A marked arrival may finish here but cannot leave this routing CB again.
bool Docking::appendTerminal(fpga::Tile &tile, fpga::CBNodeNameType type,
                             int node, bool root_dst, bool terminal_only,
                             std::vector<fpga::Wire> &path) const
{
    std::vector<fpga::Wire> terminal;
    if (!tryTerminal(tile, type, node, root_dst, terminal))
        return false;
    if (terminal_only)
        for (const auto &wire : terminal)
        {
            if (wire.from == tile.coord && wire.to == tile.coord)
                continue;
            if (wire.type != fpga::Wire::WIRE_TILE_PIN)
                return false;
            const auto *from =
                fpga::Device::current().getTile(wire.from.x, wire.from.y);
            const auto *to =
                fpga::Device::current().getTile(wire.to.x, wire.to.y);
            if (!from || !to ||
                (from != &tile && from->cb_coord != tile.coord) ||
                (to != &tile && to->cb_coord != tile.coord))
                return false;
        }

    path.insert(path.end(), terminal.begin(), terminal.end());
    return true;
}

// Explore longer typed internal paths only after the angle trace has tried
// its direct and single-bridge exits. The on-path set prevents local cycles.
bool Docking::searchForwardInternal(
    fpga::Tile &start, fpga::CBNodeNameType start_type, int start_node,
    const DockingForwardVisitor &visit, bool &limited) const
{
    limited = false;
    if (!start.cb_type ||
        (start.cb_type->local_local.values.empty() &&
         start.cb_type->joint_joint.values.empty() &&
         start.cb_type->joint_local.values.empty() &&
         start.cb_type->local_by_local.values.empty()))
        return false;

    constexpr size_t max_states = 16384;
    constexpr size_t max_depth = 2048;
    using Path = DockingPathLink<DockingForwardNode>;
    size_t states = 0;
    const auto &device = fpga::Device::current();

    auto offer = [&](const Path &path)
    {
        std::vector<DockingForwardNode> candidate;
        candidate.reserve(path.size);
        path.appendInOrder(candidate);
        return visit(candidate);
    };

    auto walk = [&](auto &&self, fpga::Tile &tile,
                    fpga::CBNodeNameType type, int node, bool extended,
                    const Path *parent) -> bool
    {
        if (!tile.cb_type || node < 0 || node >= CB_MAX_NODES)
            return false;
        if (states >= max_states || (parent && parent->size >= max_depth))
        {
            limited = true;
            return false;
        }

        if (parent &&
            (terminalMask(tile, type).testBit(node) ||
             parent->contains([&](const DockingForwardNode &at)
             {
                 return at.tile == &tile && at.type == type && at.node == node;
             })))
            return false;

        const Path path{{&tile, type, node}, parent};
        // A dedicated physical LOCAL link starts the next angle-guided hop.
        if (&tile != &start)
            return offer(path);

        ++states;
        countRouteSearchExpansion(RouteSearchEngine::docking_forward);
        if (extended &&
            (type == fpga::CB_NODE_SRC ||
             (type == fpga::CB_NODE_LOCAL && hasLocalTerminal())) &&
            offer(path))
            return true;

        const bool reserved_local =
            type == fpga::CB_NODE_LOCAL && parent &&
            (tile.pin_state.leased_nodes.testBit(node) ||
             inputLocalReserved(tile, node));
        bool found = false;
        if (type != fpga::CB_NODE_SRC && !reserved_local)
        {
            tile.cb_type->ensureDerivedMasks();
            auto visit_mask = [&](fpga::CBNodeNameType next_type,
                                  const NodeMask &nodes)
            {
                const bool next_extended =
                    extended ||
                    ((type == fpga::CB_NODE_LOCAL || type == fpga::CB_NODE_JOINT) &&
                     (next_type == fpga::CB_NODE_LOCAL ||
                      next_type == fpga::CB_NODE_JOINT));
                return fullSearch(nodes, 0, CB_MAX_NODES, [&](int next)
                {
                    return self(self, tile, next_type, next, next_extended, &path);
                });
            };

            if (type == fpga::CB_NODE_DST)
                found = visit_mask(fpga::CB_NODE_SRC,
                                   tile.cb_type->dst_src.get(node).jump) ||
                        visit_mask(fpga::CB_NODE_LOCAL,
                                   tile.cb_type->dst_local.get(node).local) ||
                        visit_mask(fpga::CB_NODE_JOINT,
                                   tile.cb_type->dst_joint.get(node).joint);
            else if (type == fpga::CB_NODE_LOCAL)
            {
                found = visit_mask(fpga::CB_NODE_SRC,
                                   tile.cb_type->local_src.get(node).jump) ||
                        visit_mask(fpga::CB_NODE_LOCAL,
                                   tile.cb_type->local_local.get(node).local) ||
                        visit_mask(fpga::CB_NODE_JOINT,
                                   tile.cb_type->local_joint.get(node).joint);
                if (!found)
                {
                    const auto targets = device.resolveLocalTargets(tile, node);
                    found = fullSearch(0, targets.size(), [&](size_t index)
                    {
                        const auto &target = targets[index];
                        return target.tile && self(self, *target.tile,
                                                   target.node_type, target.node,
                                                   true, &path);
                    });
                }
            }
            else if (type == fpga::CB_NODE_JOINT)
                found = visit_mask(fpga::CB_NODE_SRC,
                                   tile.cb_type->joint_src.get(node).jump) ||
                        visit_mask(fpga::CB_NODE_LOCAL,
                                   tile.cb_type->joint_local.get(node).local) ||
                        visit_mask(fpga::CB_NODE_JOINT,
                                   tile.cb_type->joint_joint.get(node).joint);
        }

        return found;
    };

    return walk(walk, start, start_type, start_node, false, nullptr);
}

// Preserve a blocked landing for the caller's later targeted cut attempt.
void Docking::recordBlockedArrival(fpga::Tile &tile, int dst) const
{
    if (blocked_arrival)
        blocked_arrival(tile, dst);
}

// Check a candidate source placement while its speculative path is leased.
bool Docking::hasDriver() const
{
    return driver_probe && static_cast<bool>(*driver_probe);
}

bool Docking::tryDriver(fpga::Tile &tile, int src,
                        BackwardTakeoffChoice &choice) const
{
    return hasDriver() && canPlaceIn(tile) &&
           (*driver_probe)(tile, src, choice);
}

bool Docking::driverStopped() const
{
    return driver_cancel && *driver_cancel && (*driver_cancel)();
}

const fpga::CBState *Docking::driverStateOverride(fpga::Tile &tile) const
{
    if (!driver_state)
        return nullptr;
    const auto found = driver_state->find(&tile);
    return found == driver_state->end() ? nullptr : &found->second;
}

const fpga::CBState &Docking::driverState(fpga::Tile &tile) const
{
    if (const auto *state = driverStateOverride(tile))
        return *state;
    return tile.cb;
}

bool combinatorialRouteVisitsValid(const std::vector<fpga::Wire> &route,
                                   unsigned max_visits)
{
    if (max_visits == 0)
    {
        return route.empty();
    }

    std::unordered_map<uint64_t, unsigned> visits;
    uint64_t previous = 0;
    bool has_previous = false;
    auto append = [&](const fpga::Coord &coord)
    {
        if (coord.x < 0 || coord.y < 0)
        {
            return true;
        }

        uint64_t key =
            (static_cast<uint64_t>(static_cast<uint32_t>(coord.x)) << 32) |
            static_cast<uint32_t>(coord.y);
        if (has_previous && previous == key)
        {
            return true;
        }

        previous = key;
        has_previous = true;
        return ++visits[key] <= max_visits;
    };

    for (const fpga::Wire &fragment : route)
    {
        if (!append(fragment.from) || !append(fragment.to))
        {
            return false;
        }

    }

    return true;
}

bool materializeDockingBridge(const DockingBridgeBlocker &bridge,
                              DockingResult &result)
{
    if (!bridge.valid || !bridge.joins_frontiers ||
        bridge.backward_suffix.empty())
    {
        return false;
    }

    const fpga::Wire &edge = bridge.backward_suffix.front();
    if (edge.type != fpga::Wire::WIRE_CROSSBAR ||
        edge.from.x != bridge.tile.x || edge.from.y != bridge.tile.y ||
        edge.local != bridge.dst || edge.jump != bridge.src ||
        edge.joint != bridge.joint || edge.joint2 != bridge.joint2 ||
        edge.to.x != bridge.landing_tile.x ||
        edge.to.y != bridge.landing_tile.y || edge.dst != bridge.landing_dst)
    {
        return false;
    }

    if (!bridge.forward_prefix.empty())
    {
        const fpga::Wire &prefix_end = bridge.forward_prefix.back();
        if (prefix_end.to.x != bridge.tile.x ||
            prefix_end.to.y != bridge.tile.y || prefix_end.dst != bridge.dst)
        {
            return false;
        }

    }

    result.fragments = bridge.forward_prefix;
    result.fragments.insert(result.fragments.end(),
                            bridge.backward_suffix.begin(),
                            bridge.backward_suffix.end());
    if (!combinatorialRouteVisitsValid(result.fragments))
    {
        result.fragments.clear();
        ++result.tile_visit_reject_count;
        return false;
    }

    result.success = true;
    return true;
}

// Keep reverse arrivals short-first when constructing the numeric index.
// Stable insertion also handles cache extensions; traversal needs no sorting.
static void insertBackwardSource(std::vector<BackwardResolveSource> &sources,
                                 const BackwardResolveSource &source,
                                 fpga::Coord target)
{
    auto length_squared = [&](const BackwardResolveSource &candidate)
    {
        const int64_t dx = int64_t(candidate.tile->coord.x) - target.x;
        const int64_t dy = int64_t(candidate.tile->coord.y) - target.y;
        return dx * dx + dy * dy;
    };

    auto position = std::upper_bound(
        sources.begin(), sources.end(), length_squared(source),
        [&](int64_t length, const BackwardResolveSource &candidate)
        { return length < length_squared(candidate); });
    sources.insert(position, source);
}

BackwardResolveIndex buildBackwardResolveIndex(
    fpga::Device &device, fpga::Coord center, int radius,
    const std::function<bool(const fpga::Coord &)> &include_source,
    BackwardResolveCache *shared_cache)
{
    BackwardResolveIndex result;
    result.center = center;
    result.radius = radius;
    result.shared_cache = shared_cache;
    for (int y = center.y - radius; y <= center.y + radius; ++y)
    {
        for (int x = center.x - radius; x <= center.x + radius; ++x)
        {
            fpga::Coord source_coord{x, y};
            if (!withinSearchWindow(source_coord, center, radius) ||
                (include_source && !include_source(source_coord)))
            {
                continue;
            }

            fpga::Tile *source_tile = device.getTile(x, y);
            if (!source_tile || !source_tile->cb_type)
            {
                continue;
            }

            // Match Device::resolveLocalTargets exactly. Dedicated links are
            // tied to physical grid coordinates, including resource-side views
            // that the generic jump index redirects below. Build them once with
            // that index.
            if (!shared_cache ||
                shared_cache->processed_local_tiles.insert(source_tile).second)
            {
                auto &incoming = shared_cache ? shared_cache->local_incoming
                                              : result.local_incoming;
                for (const auto &[local, entries] :
                     source_tile->cb_type->local_by_local.values)
                {
                    if (entries.empty())
                        continue;
                    for (const auto &target :
                         device.resolveLocalTargets(*source_tile, local))
                    {
                        if (!target.tile)
                            continue;
                        const auto c = target.tile->coord;
                        incoming[{c.x, c.y, target.node_type, target.node}]
                            .push_back({source_tile, int(local)});
                    }

                }

            }

            // Resource-side tile views can alias the same physical switchbox.
            // Reverse routing indexes only the tile that owns the lease state.
            if (device.routeTile(*source_tile) != source_tile)
            {
                continue;
            }

            if (shared_cache &&
                !shared_cache->processed_tiles.insert(source_tile).second)
            {
                continue;
            }

            if (shared_cache)
                shared_cache->trace.prepared = false;

            for (const auto &[src_key, entries] :
                 source_tile->cb_type->dst_by_src.values)
            {
                ++result.mapping_scan_count;
                if (entries.empty())
                {
                    continue;
                }

                int src = src_key;
                const std::vector<BackwardResolveArc> *arcs = nullptr;
                std::vector<BackwardResolveArc> uncached_arcs;
                BackwardResolveSourceKey source_key{source_tile->cb_type, src};
                if (shared_cache)
                {
                    auto known = shared_cache->arcs.find(source_key);
                    if (known != shared_cache->arcs.end())
                    {
                        arcs = &known->second;
                    }

                }

                if (!arcs)
                {
                    for (const fpga::TileJumpTarget &target :
                         device.resolveJumpTargets(*source_tile, src))
                    {
                        if (!target.tile || !target.tile->cb_type ||
                            target.dst_node < 0)
                        {
                            continue;
                        }

                        uncached_arcs.push_back(BackwardResolveArc{
                            target.tile->coord - source_tile->coord,
                            target.dst_node, target.jump_node});
                    }

                    // A source near the chip edge may have no physical landing.
                    // That empty result is coordinate-specific, not proof that
                    // this CB type has no such wire anywhere on the chip.
                    if (shared_cache && !uncached_arcs.empty())
                    {
                        arcs =
                            &shared_cache->arcs
                                 .emplace(source_key, std::move(uncached_arcs))
                                 .first->second;
                    }

                    else
                    {
                        arcs = &uncached_arcs;
                    }

                }

                if (shared_cache)
                {
                    for (const BackwardResolveArc &arc : *arcs)
                    {
                        fpga::Coord target_coord =
                            source_tile->coord + arc.delta;
                        BackwardResolveKey target{target_coord.x,
                                                  target_coord.y, arc.dst};
                        insertBackwardSource(
                            shared_cache->incoming[target],
                            BackwardResolveSource{source_tile, src,
                                                  arc.route_jump},
                            target_coord);
                    }

                    continue;
                }

                std::unordered_set<BackwardResolveKey, BackwardResolveKeyHash>
                    source_targets;
                for (const BackwardResolveArc &arc : *arcs)
                {
                    fpga::Coord target_coord = source_tile->coord + arc.delta;
                    if (!withinSearchWindow(target_coord, center, radius))
                    {
                        continue;
                    }

                    BackwardResolveKey key{target_coord.x, target_coord.y,
                                           arc.dst};
                    if (!source_targets.insert(key).second)
                    {
                        continue;
                    }

                    insertBackwardSource(
                        result.sources[key],
                        BackwardResolveSource{source_tile, src, arc.route_jump},
                        target_coord);
                    ++result.mapping_reaches_count;
                }

            }

        }

    }

    return result;
}

const std::vector<BackwardResolveSource> *
resolveBackwardSources(BackwardResolveIndex &index,
                       const BackwardResolveKey &key,
                       bool include_external_sources)
{
    if (index.shared_cache && include_external_sources)
    {
        // Do not populate/reuse the radius-filtered view for this lookup. A
        // prior bounded lookup can legitimately be empty for an existing
        // incoming wire.
        auto incoming = index.shared_cache->incoming.find(key);
        return incoming == index.shared_cache->incoming.end()
                   ? nullptr
                   : &incoming->second;
    }

    if (index.shared_cache && index.resolved_keys.insert(key).second)
    {
        auto incoming = index.shared_cache->incoming.find(key);
        if (incoming != index.shared_cache->incoming.end())
        {
            for (const BackwardResolveSource &source : incoming->second)
            {
                if (!source.tile || !withinSearchWindow(source.tile->coord,
                                                  index.center, index.radius))
                {
                    continue;
                }

                index.sources[key].push_back(source);
                ++index.mapping_reaches_count;
            }

        }

    }

    auto sources = index.sources.find(key);
    return sources == index.sources.end() ? nullptr : &sources->second;
}

DockingResult
dockGrounding(fpga::Tile &forward_tile, int forward_dst,
              const std::string &forward_dst_wire, fpga::Tile &target_tile,
              NodeMask pin_nodes, int max_depth, int radius,
              bool trace_backward_attempts, NodeMask reserved_terminal_joints,
              BackwardResolveIndex *backward_index, bool source_local,
              bool allow_takeoff_preemption,
              size_t *expansions_left)
{
    if (max_depth < 0)
        max_depth = dockingHopLimit(radius);
    // Standalone calls build topology once for both searches. The production
    // router already supplies its shared complete device index.
    BackwardResolveIndex standalone_index;
    if (!backward_index)
    {
        auto &device = fpga::Device::current();
        standalone_index = buildBackwardResolveIndex(
            device, {device.size_width / 2, device.size_height / 2},
            std::max(device.size_width, device.size_height));
        standalone_index.center = target_tile.coord;
        standalone_index.radius = radius;
        backward_index = &standalone_index;
    }

    auto retain_previous = [](DockingResult &expanded, DockingResult &result)
    {
        // Counters describe all work; terminal counts describe the unchanged
        // terminal alternatives. The topology itself was indexed only once.
        expanded.forward_push_count += result.forward_push_count;
        expanded.backward_push_count += result.backward_push_count;
        expanded.forward_pop_count += result.forward_pop_count;
        expanded.backward_pop_count += result.backward_pop_count;
        expanded.backward_missing_prev_dst_count +=
            result.backward_missing_prev_dst_count;
        expanded.backward_topology_reject_count +=
            result.backward_topology_reject_count;
        expanded.backward_busy_reject_count +=
            result.backward_busy_reject_count;
        expanded.backward_seen_reject_count +=
            result.backward_seen_reject_count;
        expanded.backward_deadend_count += result.backward_deadend_count;
        expanded.backward_deadend_reject_count +=
            result.backward_deadend_reject_count;
        expanded.tile_visit_reject_count += result.tile_visit_reject_count;
        expanded.backward_mapping_scan_count =
            std::max(result.backward_mapping_scan_count,
                     expanded.backward_mapping_scan_count);
        expanded.backward_mapping_reaches_count =
            std::max(result.backward_mapping_reaches_count,
                     expanded.backward_mapping_reaches_count);
        auto prepend = [](auto &to, auto &from)
        {
            to.insert(to.begin(), std::make_move_iterator(from.begin()),
                      std::make_move_iterator(from.end()));
        };

        prepend(expanded.backward_attempts, result.backward_attempts);
        if (!expanded.success)
        {
            // Keep the previously reachable bridge/terminal proposals first
            // rather than replacing them with a different truncated frontier.
            prepend(expanded.blocked_bridges, result.blocked_bridges);
            prepend(expanded.forward_frontier, result.forward_frontier);
            prepend(expanded.backward_frontier, result.backward_frontier);
            if (result.blocked_terminal_reachable)
            {
                expanded.blocked_terminal_reachable = true;
                expanded.blocked_terminal_fragments =
                    std::move(result.blocked_terminal_fragments);
                expanded.blocked_dst = result.blocked_dst;
                expanded.blocked_pin = result.blocked_pin;
                expanded.blocked_joint = result.blocked_joint;
                expanded.blocked_joint2 = result.blocked_joint2;
            }

        }

    };

    const auto run = [&](bool bounded_reverse)
    {
        return dockGroundingImpl(
            forward_tile, forward_dst, forward_dst_wire, target_tile, pin_nodes,
            DockingOptions{max_depth, radius, trace_backward_attempts,
                           reserved_terminal_joints, backward_index,
                           bounded_reverse, source_local, allow_takeoff_preemption,
                           expansions_left});
    };

    DockingResult result = run(true);
    const bool local_success = result.success;
    const auto extend = [&](bool bounded_reverse)
    {
        if (result.success || InputRepairBudget::stopped() ||
            (expansions_left && *expansions_left == 0))
            return;
        auto candidate = run(bounded_reverse);
        retain_previous(candidate, result);
        result = std::move(candidate);
    };

    extend(false);

    if (std::getenv("SCALEPNR_AUDIT_DOCK_WINDOW"))
    {
        std::fprintf(stderr,
                     "DOCK_WINDOW_RESULT from=(%d,%d)/%d target=(%d,%d) "
                     "local_success=%d expanded=%d success=%d bpush=%d\n",
                     forward_tile.coord.x, forward_tile.coord.y, forward_dst,
                     target_tile.coord.x, target_tile.coord.y, local_success,
                     !local_success, result.success,
                     result.backward_push_count);
    }

    return result;
}

// Validate an input against its existing driver/tree until success or
// cancellation. Unlike placement enumeration, reaching the driver can finish
// immediately.
BackwardTakeoffRoute routeBackwardToInput(
    fpga::Tile &target_tile, NodeMask pin_nodes, fpga::Coord source_hint,
    int radius, const BackwardTakeoffProbe &source_probe,
    BackwardResolveIndex *backward_index, const BackwardTakeoffCancel &cancel,
    const BackwardTakeoffStateView *state_view,
    const RouteLandingOffsets *anchors, int max_depth)
{
    return routeBackwardToTakeoff(target_tile, pin_nodes, source_hint,
                                  max_depth, radius, -1, source_probe,
                                  backward_index, cancel, 0, 0, 0, state_view,
                                  anchors, source_probe);
}

// Trace free numeric predecessors until Takeoff or a retained landing is reached.
// Used by bounded input routing and same-source prefix continuation.
BackwardTakeoffRoute
routeBackwardToTakeoff(fpga::Tile &target_tile, NodeMask pin_nodes,
                           fpga::Coord source_hint, int max_depth, int radius,
                           int source_radius, const BackwardTakeoffProbe &probe,
                           BackwardResolveIndex *prebuilt_backward_index,
                           const BackwardTakeoffCancel &cancel,
                           size_t max_expansions, size_t probe_offset,
                           size_t max_probes,
                           const BackwardTakeoffStateView *state_view,
                           const RouteLandingOffsets *anchors,
                           const BackwardTakeoffProbe &preferred_probe,
                           const BackwardTakeoffPathProbe &path_probe)
{
    BackwardTakeoffRoute result;
    // This reads the active per-net trace dynamically: the deadline window may
    // enable it in the middle of this search. It never participates in route
    // selection.
    auto trace = []() -> std::ostream *
    {
        return RouteCongestionTrace::current
                   ? &RouteCongestionTrace::current->stream()
                   : nullptr;
    };

    struct SearchReport
    {
        BackwardTakeoffRoute &result;

        ~SearchReport()
        {
            if (RouteCongestionTrace::current)
            {
                auto &out = RouteCongestionTrace::current->stream();
                out << "BACKWARD_END success=" << result.success
                    << " expanded=" << result.expanded
                    << " edges=" << result.incoming_edges
                    << " probes=" << result.probe_calls
                    << " scanned=" << result.probe_candidates_scanned
                    << " remaining_frontier=" << result.remaining_frontier
                    << " failed_states=" << result.failed_states
                    << " failure_cache_hits=" << result.failure_cache_hits
                    << '\n';
                out.flush();
            }

        }

    } search_report{result};

    if (auto *out = trace())
        *out << "BACKWARD_BEGIN target=(" << target_tile.coord.x << ','
             << target_tile.coord.y << ") source_hint=(" << source_hint.x << ','
             << source_hint.y << ") radius=" << radius
             << " source_radius=" << source_radius
             << " probe_offset=" << probe_offset << " max_probes=" << max_probes
             << '\n';
    result.failure_tile = &target_tile;
    if (!target_tile.cb_type || pin_nodes == NodeMask{} ||
        (!probe && !path_probe && (!anchors || anchors->empty())) ||
        radius <= 0)
    {
        return result;
    }

    std::unordered_map<fpga::Tile *, NodeMask> retained_dsts;
    if (anchors)
        for (const auto &[landing, offset] : *anchors)
        {
            const auto &[tile, dst] = landing;
            if (tile && dst >= 0 && dst < CB_MAX_NODES)
                retained_dsts[tile].setBit(dst);
        }

    auto state = [&](fpga::Tile &tile) -> const fpga::CBState &
    {
        if (state_view)
        {
            auto found = state_view->find(&tile);
            if (found != state_view->end())
            {
                return found->second;
            }

        }

        return tile.cb;
    };

    const size_t max_takeoff_probes = max_probes == 0
                                          ? std::numeric_limits<size_t>::max()
                                          : std::max<size_t>(2, max_probes);
    BackwardResolveIndex local_index;
    BackwardResolveIndex *index = prebuilt_backward_index;
    if (!index)
    {
        local_index = buildBackwardResolveIndex(fpga::Device::current(),
                                                target_tile.coord, radius);
        index = &local_index;
    }

    auto accept_takeoff = [&](const BackwardResolveSource &source,
                              const DockingHop &node,
                              const BackwardTakeoffProbe &selected_probe,
                              bool use_path_probe = false)
    {
        std::vector<fpga::Wire> proposed;
        auto materialize = [&](const BackwardTakeoffChoice &choice)
            -> const std::vector<fpga::Wire> &
        {
            if (proposed.empty())
            {
                proposed.emplace_back();
                auto suffix = node.suffix();
                proposed.insert(proposed.end(),
                                std::make_move_iterator(suffix.begin()),
                                std::make_move_iterator(suffix.end()));
            }

            fpga::Wire &edge = proposed.front();
            edge.from = source.tile->coord;
            edge.to = node.tile->coord;
            edge.local = choice.local;
            edge.jump = source.src;
            edge.route_jump = source.route_jump;
            edge.dst = node.dst;
            edge.joint = choice.joint;
            edge.joint2 = choice.joint2;
            edge.pos = 0;
            markGraphArrivals(proposed);
            return proposed;
        };

        BackwardTakeoffChoice takeoff;
        if (auto *out = trace())
            *out << "PROBE_BEGIN tile=(" << source.tile->coord.x << ','
                 << source.tile->coord.y << ") src=" << source.src
                 << " depth=" << node.depth << " placement=" << use_path_probe
                 << '\n';
        bool accepted = use_path_probe && path_probe
                            ? path_probe(*source.tile, source.src, takeoff,
                                         std::ref(materialize))
                            : selected_probe(*source.tile, source.src, takeoff);
        if (auto *out = trace())
            *out << "PROBE_END tile=(" << source.tile->coord.x << ','
                 << source.tile->coord.y << ") src=" << source.src
                 << " accepted=" << accepted << " local=" << takeoff.local
                 << " joint=" << takeoff.joint << " joint2=" << takeoff.joint2
                 << " counted=" << takeoff.counts_toward_probe_limit << '\n';
        if (takeoff.counts_toward_probe_limit)
        {
            ++result.probe_calls;
        }

        if (!accepted || takeoff.local < 0 ||
            !canUsePhysicalJump(state(*source.tile), takeoff.local, source.src,
                                takeoff.joint, takeoff.joint2, true))
        {
            if (auto *out = trace())
                *out << "PROBE_REJECT reason="
                     << (!accepted           ? "placement_or_input_proof"
                         : takeoff.local < 0 ? "no_local"
                                             : "takeoff_busy")
                     << '\n';
            return false;
        }

        materialize(takeoff);
        fpga::Wire &edge = proposed.front();
        edge.from_wire_name =
            fromWireName(*source.tile, fpga::CB_NODE_LOCAL, takeoff.local,
                         source.src, takeoff.joint, {});
        edge.src_wire_name =
            srcWireName(*source.tile, fpga::CB_NODE_LOCAL, takeoff.local,
                        source.src, takeoff.joint, {});
        edge.dst_wire_name = node.dst_wire;
        result.fragments = std::move(proposed);
        if (!combinatorialRouteVisitsValid(result.fragments))
        {
            if (auto *out = trace())
                *out << "PROBE_REJECT reason=tile_visit_limit\n";
            ++result.tile_visit_reject_count;
            result.fragments.clear();
            return false;
        }

        result.source_tile = source.tile;
        result.source_src = source.src;
        result.takeoff = takeoff;
        result.success = true;
        return true;
    };

    const bool anchors_only = anchors && !preferred_probe && !probe && !path_probe;
    int shortest_anchor = std::numeric_limits<int>::max();

    // Extend an existing partial route only through its exact numeric landing.
    // The landing remains owned by the prefix; the new suffix leases its SRC.
    auto accept_anchor =
        [&](const BackwardResolveSource &source, const DockingHop &node)
    {
        if (!anchors || !source.tile || !source.tile->cb_type ||
            (anchors_only && node.depth + 1 >= shortest_anchor))
        {
            return false;
        }

        auto tile_anchors = retained_dsts.find(source.tile);
        if (tile_anchors == retained_dsts.end())
        {
            return false;
        }

        source.tile->cb_type->ensureDerivedMasks();
        NodeMask candidate_dsts =
            tile_anchors->second &
            source.tile->cb_type->dsts_reaching_src.get(source.src).jump;
        return fullSearch(candidate_dsts, 0, CB_MAX_NODES,
            [&](int anchor_dst)
            {
                const auto found = anchors->find({source.tile, anchor_dst});
                if (found == anchors->end())
                {
                    return false;
                }

                ++result.anchor_candidates;
                int joint2 = -1;
                int joint = selectJointToSrc(*source.tile, fpga::CB_NODE_DST,
                                             anchor_dst, source.src, &joint2);
                const auto &crossbar = state(*source.tile);
                const bool shared_entry = crossbar.dst_busy.jump.testBit(anchor_dst);
                if (joint == -2 ||
                    !canUsePhysicalJump(crossbar, anchor_dst, source.src,
                                        joint, joint2, shared_entry))
                {
                    return false;
                }

                fpga::Wire edge;
                edge.from = source.tile->coord;
                edge.to = node.tile->coord;
                edge.local = anchor_dst;
                edge.jump = source.src;
                edge.route_jump = source.route_jump;
                edge.dst = node.dst;
                edge.joint = joint;
                edge.joint2 = joint2;
                edge.pos = shared_entry ? ROUTE_POS_FORK : ROUTE_POS_TRANSIT;
                edge.owns_dst = !shared_entry;
                edge.from_wire_name = dstName(*source.tile, anchor_dst);
                edge.src_wire_name =
                    srcWireName(*source.tile, fpga::CB_NODE_DST, anchor_dst,
                                source.src, joint, dstName(*source.tile, anchor_dst));
                edge.dst_wire_name = node.dst_wire;
                std::vector<fpga::Wire> candidate{edge};
                node.appendSuffix(candidate);
                markGraphArrivals(candidate);
                if (!combinatorialRouteVisitsValid(candidate))
                {
                    ++result.tile_visit_reject_count;
                    return false;
                }

                result.fragments = std::move(candidate);
                shortest_anchor = node.depth + 1;
                result.source_tile = source.tile;
                result.source_src = source.src;
                result.anchor_id = found->second;
                result.completed_from_anchor = true;
                result.success = true;
                return !anchors_only || shortest_anchor == 1;
            });
    };

    using InternalNode = std::pair<fpga::CBNodeNameType, int>;
    using InternalInputs =
        std::unordered_map<unsigned, std::vector<InternalNode>>;
    std::unordered_map<const fpga::CBType *, InternalInputs> bridge_inputs;
    using InternalPath = DockingPathLink<InternalNode>;
    const auto visit_local_bridges = [&](fpga::Tile &tile, int src,
                                         const auto &visit)
    {
        const auto &live = state(tile);
        if (live.src_busy.jump.testBit(src))
            return false;
        auto [cache, inserted] = bridge_inputs.try_emplace(tile.cb_type);
        auto key = [](fpga::CBNodeNameType kind, int node)
        { return (unsigned(kind) << 16) | unsigned(node); };
        if (inserted)
        {
            const auto &cb = *tile.cb_type;
            auto invert = [&](const auto &table, auto mask,
                              fpga::CBNodeNameType from,
                              fpga::CBNodeNameType to)
            {
                for (const auto &[node, row] : table.values)
                    mask(row).for_each_set_bit(
                        [&](int next)
                        {
                            cache->second[key(to, next)].emplace_back(from,
                                                                      node);
                            return false;
                        });
            };

            auto locals = [](const auto &row) -> const NodeMask &
            { return row.local; };
            auto joints = [](const auto &row) -> const NodeMask &
            { return row.joint; };
            auto jumps = [](const auto &row) -> const NodeMask &
            { return row.jump; };
            invert(cb.local_src, jumps, fpga::CB_NODE_LOCAL, fpga::CB_NODE_SRC);
            invert(cb.joint_src, jumps, fpga::CB_NODE_JOINT, fpga::CB_NODE_SRC);
            invert(cb.local_local, locals, fpga::CB_NODE_LOCAL,
                   fpga::CB_NODE_LOCAL);
            invert(cb.joint_local, locals, fpga::CB_NODE_JOINT,
                   fpga::CB_NODE_LOCAL);
            invert(cb.dst_local, locals, fpga::CB_NODE_DST,
                   fpga::CB_NODE_LOCAL);
            invert(cb.local_joint, joints, fpga::CB_NODE_LOCAL,
                   fpga::CB_NODE_JOINT);
            invert(cb.joint_joint, joints, fpga::CB_NODE_JOINT,
                   fpga::CB_NODE_JOINT);
            invert(cb.dst_joint, joints, fpga::CB_NODE_DST,
                   fpga::CB_NODE_JOINT);
            invert(cb.src_joint, joints, fpga::CB_NODE_SRC,
                   fpga::CB_NODE_JOINT);
        }

        const auto &inputs = cache->second;
        const auto reserved = fpga::packedInputJointReservations(tile);
        const auto search = [&](const auto &self, const InternalPath &current,
                                bool has_local) -> bool
        {
            countRouteSearchExpansion(RouteSearchEngine::docking_backward);
            auto predecessors = inputs.find(key(current.value.first, current.value.second));
            if (predecessors == inputs.end())
                return false;

            const auto &choices = predecessors->second;
            return fullSearch(0, choices.size(), [&](size_t index)
            {
                const auto [kind, node] = choices[index];
                const InternalNode prior{kind, node};
                if (current.contains([&](const InternalNode &active)
                    { return active == prior; }))
                    return false;
                if (kind == fpga::CB_NODE_LOCAL &&
                    (live.local_busy.local.testBit(node) ||
                     tile.isPinNodeLeased(node) || inputLocalReserved(tile, node)))
                    return false;
                if (kind == fpga::CB_NODE_JOINT &&
                    (live.joint_busy.jump.testBit(node) || reserved.testBit(node)))
                    return false;
                if (kind == fpga::CB_NODE_SRC && live.src_busy.jump.testBit(node))
                    return false;
                const InternalPath child{prior, &current};
                if (kind == fpga::CB_NODE_DST)
                    return has_local && !live.dst_busy.jump.testBit(node) && visit(child);
                return self(self, child, has_local || kind == fpga::CB_NODE_LOCAL);
            });
        };

        return search(search, InternalPath{{fpga::CB_NODE_SRC, src}, nullptr}, false);
    };

    const auto stopped_by_caller = [&] { return cancel && cancel(); };
    size_t candidate_index = 0;
    bool current_placement = preferred_probe && probe_offset == 0;
    // Keep the exact occupied boundaries for the caller's preemption policy.
    // These are reported edges, never open paths or queued continuations.
    bool has_blocked_path = false;

    const auto visit_sources = [&](const BackwardResolveSource &source,
                                   const DockingHop &node)
    {
        if (accept_anchor(source, node))
            return true;
        const int distance =
            std::max(std::abs(source.tile->coord.x - source_hint.x),
                     std::abs(source.tile->coord.y - source_hint.y));
        const bool near_source = source_radius < 0 || distance <= source_radius;
        if (current_placement)
        {
            ++result.takeoff_candidates;
            ++result.probe_candidates_scanned;
            return accept_takeoff(source, node, preferred_probe);
        }

        if (near_source)
            ++result.source_neighborhood_edges;
        if (!near_source || (!probe && !path_probe))
            return false;
        ++result.takeoff_candidates;
        if (candidate_index++ < probe_offset)
            return false;
        if (result.probe_calls >= max_takeoff_probes)
        {
            result.remaining_frontier = 1;
            return true;
        }

        ++result.probe_candidates_scanned;
        return accept_takeoff(source, node, probe, true);
    };

    const auto walk = [&](const auto &self, const DockingHop &node) -> bool
    {
        if (stopped_by_caller())
            return true;
        if (anchors_only && node.depth + 1 >= shortest_anchor)
            return false;
        if ((max_expansions && result.expanded >= max_expansions) ||
            !InputRepairBudget::expand())
        {
            result.expansion_limit_reached = true;
            result.remaining_frontier = 1;
            return true;
        }

        ++result.expanded;
        countRouteSearchExpansion(RouteSearchEngine::docking_backward);
        auto *out = trace();
        if (out)
            *out << "BACKWARD_VISIT tile=(" << node.tile->coord.x << ','
                 << node.tile->coord.y << ") dst=" << node.dst
                 << " depth=" << node.depth << '\n';
        const auto key = BackwardResolveKey{node.tile->coord.x, node.tile->coord.y,
                                            node.dst};
        const bool deepest = node.depth > result.diagnostic_depth;
        if (deepest)
        {
            result.diagnostic_depth = node.depth;
            result.diagnostic_depth_limit_reached = false;
            result.diagnostic_incoming_sources = 0;
            result.diagnostic_cached_sources = 0;
            result.diagnostic_window_sources = 0;
            result.diagnostic_previous_dsts = 0;
            result.diagnostic_free_previous_dsts = 0;
            result.diagnostic_children = 0;
            result.diagnostic_key_was_resolved = index->resolved_keys.contains(key);
            if (!has_blocked_path)
            {
                result.diagnostic_fragments = node.suffix();
                result.failure_tile = node.tile;
                result.failure_dst = node.dst;
            }

            if (index->shared_cache)
            {
                const auto cached = index->shared_cache->incoming.find(key);
                if (cached != index->shared_cache->incoming.end())
                {
                    result.diagnostic_cached_sources = cached->second.size();
                    result.diagnostic_window_sources = std::count_if(
                        cached->second.begin(), cached->second.end(),
                        [&](const BackwardResolveSource &source)
                        {
                            return source.tile && withinSearchWindow(
                                source.tile->coord, index->center, index->radius);
                        });
                }

            }

        }

        const auto *incoming = resolveBackwardSources(*index, key);
        if (!incoming)
            return false;
        if (deepest)
            result.diagnostic_incoming_sources = incoming->size();
        if (max_depth > 0 && node.depth >= max_depth)
        {
            if (deepest)
                result.diagnostic_depth_limit_reached = true;
            return false;
        }

        const bool dst_deadend = node.tile->cb.dst_deadend.jump.testBit(node.dst);
        if (dst_deadend)
            ++result.failure_cache_hits;

        // A takeoff or a retained anchor at this hop can finish the search.
        // Test those endpoints before descending through any predecessor DST.
        const auto usable_source = [&](const BackwardResolveSource &source)
        {
            if (!source.tile || !source.tile->cb_type ||
                node.usesSource(*source.tile, source.src))
                return false;
            if (source.tile == node.tile ||
                node.tileVisits(*source.tile) < COMBINATORIAL_TILE_VISIT_LIMIT)
                return true;
            ++result.tile_visit_reject_count;
            return false;
        };

        bool finished = fullSearch(0, incoming->size(), [&](size_t at)
        {
            const auto &source = (*incoming)[at];
            if (!usable_source(source))
                return false;
            ++result.incoming_edges;
            return stopped_by_caller() || visit_sources(source, node);
        });
        if (finished || dst_deadend)
            return finished;

        return fullSearch(0, incoming->size(), [&](size_t at)
        {
            const auto &source = (*incoming)[at];
            if (!source.tile || !source.tile->cb_type ||
                node.usesSource(*source.tile, source.src) ||
                (source.tile != node.tile &&
                 node.tileVisits(*source.tile) >= COMBINATORIAL_TILE_VISIT_LIMIT))
                return false;
            auto &tile = *source.tile;
            tile.cb_type->ensureDerivedMasks();
            const auto &dsts = tile.cb_type->dsts_reaching_src.get(source.src).jump;
            if (fullSearch(dsts, 0, CB_MAX_NODES, [&](int dst)
            {
                if (node.contains(tile, dst))
                    return false;
                if (deepest)
                    ++result.diagnostic_previous_dsts;
                int joint2 = -1;
                const int joint =
                    selectJointToSrc(tile, fpga::CB_NODE_DST, dst, source.src, &joint2);
                if (joint == -2)
                    return false;
                const auto name = dstName(tile, dst);
                const auto edge = dockingEdge(source, node, dst, joint, joint2,
                                              ROUTE_POS_TRANSIT, name);
                const DockingHop previous{&tile, dst, name, &node, edge, {},
                                          node.depth + 1};
                const auto &live = state(tile);
                if (!canUsePhysicalJump(live, dst, source.src, joint, joint2))
                {
                    ++result.blocked_reverse_edges;
                    result.diagnostic_fragments = previous.suffix();
                    result.failure_tile = &tile;
                    result.failure_dst = dst;
                    has_blocked_path = true;
                    if (out)
                        *out << "BACKWARD_EDGE from=(" << tile.coord.x << ','
                             << tile.coord.y << ") dst=" << dst << " src=" << source.src
                             << " result=busy\n";
                    if (RouteCongestionTrace::current)
                        RouteCongestionTrace::current->blocked(
                            tile, "backward_takeoff_busy",
                            {{fpga::CB_NODE_DST, dst}, {fpga::CB_NODE_SRC, source.src},
                             {fpga::CB_NODE_JOINT, joint}, {fpga::CB_NODE_JOINT, joint2}},
                            &live);
                    return false;
                }

                if (deepest && node.depth == result.diagnostic_depth)
                {
                    ++result.diagnostic_free_previous_dsts;
                    ++result.diagnostic_children;
                }

                if (out)
                    *out << "BACKWARD_EDGE from=(" << tile.coord.x << ','
                         << tile.coord.y << ") dst=" << dst << " src=" << source.src
                         << " result=descend\n";
                return self(self, previous);
            }))
                return true;

            // A relay LOCAL is part of this CB hop. Keep its typed edges in
            // this invocation while the previous landing is traced.
            return visit_local_bridges(tile, source.src, [&](const InternalPath &path)
            {
                const int dst = path.value.second;
                if (node.contains(tile, dst))
                    return false;
                std::vector<fpga::Wire> internal_edges;
                internal_edges.reserve(path.size - 1);
                const auto append = [&](const auto &self, const InternalPath &hop) -> void
                {
                    if (!hop.parent)
                        return;
                    internal_edges.push_back(typedDockingEdge(
                        {&tile, hop.value.first, hop.value.second},
                        {&tile, hop.parent->value.first, hop.parent->value.second}));
                    self(self, *hop.parent);
                };

                append(append, path);
                const auto physical = typedDockingEdge(
                    {&tile, fpga::CB_NODE_SRC, source.src},
                    {node.tile, fpga::CB_NODE_DST, node.dst});
                const DockingHop previous{&tile, dst, dstName(tile, dst),
                                          &node, physical, internal_edges,
                                          node.depth + 1};
                return self(self, previous);
            });
        });
    };

    result.probe_offset_used = probe_offset;
    const auto search_pins = [&]
    {
        fullSearch(pin_nodes, 0, CB_MAX_NODES, [&](int pin)
        {
            const auto &entries = Docking::terminalEntries(*target_tile.cb_type, pin);
            return fullSearch(0, entries.size(), [&](size_t at)
            {
                const auto &entry = entries[at];
                if (target_tile.incoming_dst_nodes != NodeMask{} &&
                    !target_tile.incoming_dst_nodes.testBit(entry.dst))
                    return false;
                const auto terminal = terminalWires(target_tile, pin, entry);
                if (result.diagnostic_fragments.empty())
                    result.diagnostic_fragments.assign(terminal.begin(), terminal.end());
                if (target_tile.isPinNodeLeased(pin) ||
                    !canLeaseIn(state(target_tile), entry.dst, pin, entry.joint, entry.joint2))
                    return false;
                const DockingHop root{&target_tile, entry.dst, terminal[0].dst_wire_name,
                                      nullptr, {}, terminal};
                return walk(walk, root);
            });
        });
    };

    search_pins();
    // A fixed placement and relocation have different permitted endpoints.
    // Exhaust the fixed choice before invoking any relocation callback.
    if (current_placement && (probe || path_probe) &&
        (&probe != &preferred_probe || path_probe) &&
        !result.success && !result.expansion_limit_reached && !stopped_by_caller())
    {
        current_placement = false;
        result.blocked_reverse_edges = 0;
        search_pins();
    }

    return result;
}

BackwardTakeoffRoute routeBackwardToAnchor(fpga::Tile &target_tile,
                                           NodeMask pin_nodes,
                                           fpga::Tile &landing_tile, int dst,
                                           int max_depth, int radius,
                                           BackwardResolveIndex *backward_index,
                                           const BackwardTakeoffCancel &cancel,
                                           size_t max_expansions)
{
    RouteLandingOffsets anchors{{{&landing_tile, dst}, 0}};
    return routeBackwardToAnchors(target_tile, pin_nodes, anchors, max_depth,
                                  radius, backward_index, cancel,
                                  max_expansions);
}

BackwardTakeoffRoute routeBackwardToAnchors(
    fpga::Tile &target_tile, NodeMask pin_nodes,
    const RouteLandingOffsets &anchors, int max_depth, int radius,
    BackwardResolveIndex *backward_index, const BackwardTakeoffCancel &cancel,
    size_t max_expansions)
{
    return routeBackwardToTakeoff(
        target_tile, pin_nodes,
        target_tile.coord,
        max_depth, radius, -1, {}, backward_index, cancel, max_expansions, 0, 0,
        nullptr, &anchors);
}

DockingResult dockIOB(fpga::Tile &forward_tile, int forward_dst,
                      const std::string &forward_dst_wire,
                      fpga::Tile &target_tile, NodeMask pin_nodes,
                      bool trace_backward_attempts,
                      NodeMask reserved_terminal_joints,
                      size_t *expansions_left)
{
    constexpr int radius = 12;
    return dockGroundingImpl(
        forward_tile, forward_dst, forward_dst_wire, target_tile, pin_nodes,
        DockingOptions{dockingHopLimit(radius), radius, trace_backward_attempts,
                       reserved_terminal_joints, nullptr, false, false,
                       false, expansions_left});
}

void Docking::retainBackwardBlocked(BackwardTakeoffRoute &result,
                                    const std::vector<fpga::RouteCutNode> &cuts)
{
    if (cuts.empty() || !result.blocked_reverse_cut.empty())
        return;
    result.blocked_reverse_cut = cuts;
    ++result.blocked_reverse_edges;
}

bool Docking::TerminalSearch::Frame::contains(
    const BackwardTerminalNode &candidate) const
{
    return (node.tile == candidate.tile && node.type == candidate.type &&
            node.node == candidate.node) ||
           (parent && parent->contains(candidate));
}

unsigned Docking::TerminalSearch::Frame::tileVisits(const fpga::Tile &tile) const
{
    const unsigned entrance =
        node.tile == &tile && (!parent || parent->node.tile != &tile);
    return entrance + (parent ? parent->tileVisits(tile) : 0);
}

void Docking::TerminalSearch::Frame::appendNodes(
    std::vector<BackwardTerminalNode> &nodes) const
{
    if (parent)
        parent->appendNodes(nodes);
    nodes.push_back(node);
}

void Docking::TerminalSearch::Frame::appendSuffix(
    std::vector<fpga::Wire> &suffix) const
{
    if (parent)
    {
        suffix.push_back(typed_edge(node, parent->node));
        parent->appendSuffix(suffix);
    }

}

void Docking::TerminalSearch::retain_typed_diagnostic(
    const Frame &frame, const BackwardTerminalNode *blocked,
    fpga::Tile &target, int pin, BackwardTakeoffRoute &result)
{
    if ((frame.size == 1 && !blocked) ||
        frame.size + (blocked ? 1 : 0) < result.diagnostic_fragments.size())
        return;
    auto &path = result.diagnostic_fragments;
    path.clear();
    if (blocked)
        path.push_back(typed_edge(*blocked, frame.node));
    frame.appendSuffix(path);
    fpga::Wire endpoint;
    endpoint.type = fpga::Wire::WIRE_TILE_PIN;
    endpoint.from = endpoint.to = target.coord;
    endpoint.local = pin;
    endpoint.setPinDirection(fpga::TILE_PIN_INPUT);
    path.push_back(endpoint);
    const auto &failure = blocked ? *blocked : frame.node;
    result.failure_tile = failure.tile;
    result.failure_dst = failure.type == fpga::CB_NODE_DST ? failure.node : -1;
}

bool Docking::TerminalSearch::tried_compact_path(
    int dst, const Frame &frame, fpga::Tile &target, int pin)
{
    if (frame.size > 3 || frame.tileVisits(target) != 1 ||
        frame.node.tile != &target ||
        (frame.parent && frame.node.type != fpga::CB_NODE_JOINT) ||
        (frame.size == 3 &&
         (frame.parent->node.tile != &target ||
          frame.parent->node.type != fpga::CB_NODE_JOINT)))
        return false;
    const int joint = frame.size == 3 ? frame.parent->node.node
                    : frame.size == 2 ? frame.node.node : -1;
    const int joint2 = frame.size == 3 ? frame.node.node : -1;
    const auto &entries = Docking::terminalEntries(*target.cb_type, pin);
    return fullSearch(0, entries.size(), [&](size_t index)
    {
        const auto &entry = entries[index];
        return entry.dst == dst && entry.joint == joint && entry.joint2 == joint2;
    });
}

void Docking::TerminalSearch::consider(
    const Frame &current, fpga::Tile *tile, fpga::CBNodeNameType type, int node,
    std::vector<Candidate> &choices, BackwardTerminalNode &blocked,
    int &blocked_angle, int &blocked_distance, fpga::Tile &target,
    fpga::Coord source_hint, int pin)
{
    if (!tile || !tile->cb_type || node < 0)
        return;
    const BackwardTerminalNode predecessor{tile, type, node};
    // Resolved LOCAL connections can leave the nominal Grounding square.
    if ((tile != current.node.tile &&
         current.tileVisits(*tile) >= COMBINATORIAL_TILE_VISIT_LIMIT) ||
        (type == fpga::CB_NODE_DST &&
         tried_compact_path(node, current, target, pin)) ||
        current.contains(predecessor))
        return;
    const auto delta = tile->coord - current.node.tile->coord;
    const int angle = fpga::CBType::anglePriorityRank(
        source_hint - current.node.tile->coord, delta);
    const int distance = std::abs(delta.x) + std::abs(delta.y);
    const auto &cb = docking->driverState(*tile);
    const bool busy =
        type == fpga::CB_NODE_LOCAL
            ? cb.local_busy.local.testBit(node) || tile->isPinNodeLeased(node) ||
                  ((tile != &target || node != pin) &&
                   inputLocalReserved(*tile, node))
        : type == fpga::CB_NODE_JOINT
            ? cb.joint_busy.jump.testBit(node)
            : type == fpga::CB_NODE_DST && cb.dst_busy.jump.testBit(node);
    if (busy)
    {
        if (angle < blocked_angle ||
            (angle == blocked_angle && distance < blocked_distance))
        {
            blocked = predecessor;
            blocked_angle = angle;
            blocked_distance = distance;
        }

        return;
    }

    choices.push_back({predecessor, static_cast<uint16_t>(angle), distance});
}

void Docking::TerminalSearch::PhysicalSourceVisitor::operator()(
    fpga::Coord at, fpga::CBNodeNameType type, int node) const
{
    if (type == fpga::CB_NODE_LOCAL)
        trace.consider(current, fpga::Device::current().getTile(at.x, at.y),
                       type, node, choices, blocked, blocked_angle,
                       blocked_distance, target, source_hint, pin);
}

void Docking::TerminalSearch::debug_ingress(std::ostream *out, fpga::Tile &tile,
                                            fpga::CBNodeNameType type, int node)
{
    if (out)
        *out << "BACKWARD_INGRESS tile=(" << tile.coord.x << ',' << tile.coord.y
             << ") type=" << type << " node=" << node << '\n';
}

// Extend one pin through typed predecessors with a local recursive cursor.
bool Docking::TerminalSearch::run(fpga::Tile &target, fpga::Coord source_hint,
                                  BackwardResolveIndex &index,
                                  std::ostream *decisions,
                                  BackwardTakeoffRoute &result, bool &stopped,
                                  int pin)
{
    const Frame root{{&target, fpga::CB_NODE_LOCAL, pin}, nullptr};
    return trace(target, source_hint, index, decisions, result, stopped, pin,
                 root);
}

// Try each free typed predecessor in source-angle order, resuming after
// failure.
bool Docking::TerminalSearch::trace(
    fpga::Tile &target, fpga::Coord source_hint, BackwardResolveIndex &index,
    std::ostream *decisions, BackwardTakeoffRoute &result, bool &stopped,
    int pin, const Frame &frame)
{
    if (docking->driverStopped())
    {
        stopped = true;
        return true;
    }

    if (remaining_expansions == 0)
    {
        result.expansion_limit_reached = true;
        stopped = true;
        return true;
    }

    --remaining_expansions;
    countRouteSearchExpansion(RouteSearchEngine::docking_backward);
    const auto &current = frame.node;
    if (current.type == fpga::CB_NODE_DST)
    {
        const auto *incoming = resolveBackwardSources(
            index, {current.tile->coord.x, current.tile->coord.y, current.node},
            true);
        if ((incoming && !incoming->empty()) ||
            current.tile->incoming_dst_nodes.testBit(current.node))
        {
            BackwardTerminalIngress ingress{current.tile, current.node, pin};
            ingress.nodes.reserve(frame.size);
            ingress.suffix.reserve(frame.size);
            frame.appendNodes(ingress.nodes);
            frame.appendSuffix(ingress.suffix);
            fpga::Wire endpoint;
            endpoint.type = fpga::Wire::WIRE_TILE_PIN;
            endpoint.from = endpoint.to = target.coord;
            endpoint.local = pin;
            endpoint.setPinDirection(fpga::TILE_PIN_INPUT);
            ingress.suffix.push_back(endpoint);
            if (docking->visitLeasedIngress(ingress, target, visitor))
                return true;
        }

    }

    // A marked DST was offered only for a direct source landing above.
    if (current.type == fpga::CB_NODE_DST &&
        current.tile->cb.dst_deadend.jump.testBit(current.node))
        return false;

    // This call keeps its own ordered alternatives while a child recurses.
    std::vector<Candidate> choices;
    BackwardTerminalNode blocked{nullptr, fpga::CB_NODE_LOCAL, -1};
    int blocked_angle = 225;
    int blocked_distance = 1 << 30;
    const auto &cb = *current.tile->cb_type;
    FullSearch::predecessors(
        cb, current.type, current.node,
        [&](fpga::CBNodeNameType kind, int node)
        {
            consider(frame, current.tile, kind, node, choices, blocked,
                     blocked_angle, blocked_distance, target, source_hint, pin);
            return false;
        });

    visitBackwardPhysicalSources(
        index, current.tile->coord, current.type, current.node,
        PhysicalSourceVisitor{*this, frame, choices, blocked, blocked_angle,
                              blocked_distance, target, source_hint, pin});
    std::stable_sort(choices.begin(), choices.end());
    choices.erase(std::unique(choices.begin(), choices.end()), choices.end());
    if (fullSearch(0, choices.size(), [&](size_t index_in_choices)
    {
        const auto &node = choices[index_in_choices].node;
        debug_ingress(decisions, *node.tile, node.type, node.node);
        const Frame child{node, &frame};
        return trace(target, source_hint, index, decisions, result, stopped, pin,
                     child);
    }))
        return true;
    retain_typed_diagnostic(frame, blocked.tile ? &blocked : nullptr,
                            target, pin, result);
    return false;
}

// Present the caller's explicit driver view only at the Docking boundary.
Docking::DriverStateScope::DriverStateScope(const Docking &docking)
{
    if (docking.driver_state)
        for (const auto &[tile, state] : *docking.driver_state)
            if (tile)
            {
                saved.emplace_back(tile, tile->cb);
                tile->cb.restoreLeases(state);
            }

}

Docking::DriverStateScope::~DriverStateScope()
{
    for (auto at = saved.rbegin(); at != saved.rend(); ++at)
        at->first->cb.restoreLeases(at->second);
}

// Access the exact typed occupancy bit used by an ingress path.
NodeMask &Docking::terminalMask(fpga::Tile &tile, fpga::CBNodeNameType type)
{
    switch (type)
    {
    case fpga::CB_NODE_LOCAL:
        return tile.cb.local_busy.local;
    case fpga::CB_NODE_JOINT:
        return tile.cb.joint_busy.jump;
    case fpga::CB_NODE_DST:
        return tile.cb.dst_busy.jump;
    default:
        return tile.cb.src_busy.jump;
    }

}

// Search the remaining internal routes from a SRC to a preceding DST.
// Typed nodes are leased in place and released as their calls return.
bool Docking::searchBackwardInternal(
    fpga::Tile &tile, int src, bool &stopped,
    const std::function<bool(int, std::span<const fpga::Wire>)> &visit) const
{
    const auto &cb = *tile.cb_type;
    if (cb.local_local.values.empty() && cb.local_joint.values.empty() &&
        cb.joint_local.values.empty() && cb.joint_joint.values.empty())
        return false;

    constexpr size_t max_depth = 2048;
    size_t remaining = 16384;
    using Path = DockingPathLink<fpga::Wire>;
    const NodeMask reserved_joints = fpga::packedInputJointReservations(tile);

    auto walk = [&](auto &&self, fpga::CBNodeNameType type, int node,
                    const Path *path) -> bool
    {
        if (driverStopped())
        {
            stopped = true;
            return true;
        }

        if (remaining == 0 || (path && path->size >= max_depth))
            return false;
        NodeMask &mask = terminalMask(tile, type);
        if (mask.testBit(node) ||
            (type == fpga::CB_NODE_LOCAL &&
             (tile.isPinNodeLeased(node) || inputLocalReserved(tile, node))) ||
            (type == fpga::CB_NODE_JOINT && reserved_joints.testBit(node)))
            return false;

        --remaining;
        countRouteSearchExpansion(RouteSearchEngine::docking_backward);
        mask.setBit(node);
        bool accepted;
        if (type == fpga::CB_NODE_DST)
        {
            accepted = false;
            if (path && path->size > 2)
            {
                std::vector<fpga::Wire> reversed;
                reversed.reserve(path->size);
                path->appendInOrder(reversed);
                accepted = visit(node, reversed);
            }

        }
        else
            accepted = FullSearch::predecessors(
                cb, type, node, [&](fpga::CBNodeNameType prior, int id)
                {
                    const Path edge{TerminalSearch::typed_edge(
                                        {&tile, prior, id}, {&tile, type, node}),
                                    path};
                    return self(self, prior, id, &edge);
                });
        mask.clearBit(node);
        return accepted;
    };

    return walk(walk, fpga::CB_NODE_SRC, src, nullptr);
}

Docking::TerminalLeaseScope::~TerminalLeaseScope()
{
    if (leased)
        for (const auto &node : nodes)
            terminalMask(*node.tile, node.type).clearBit(node.node);
}

// Lease only the selected ingress nodes; the recursive trace leases each hop.
bool Docking::visitLeasedIngress(
    const BackwardTerminalIngress &ingress, fpga::Tile &target,
    const std::function<bool(const BackwardTerminalIngress &)> &visitor) const
{
    DriverStateScope view(*this);
    if (ingress.tile->incoming_dst_nodes != NodeMask{} &&
        !ingress.tile->incoming_dst_nodes.testBit(ingress.dst))
        return false;
    for (const auto &node : ingress.nodes)
    {
        if (terminalMask(*node.tile, node.type).testBit(node.node))
            return false;
        if (node.type == fpga::CB_NODE_LOCAL &&
            (node.tile->isPinNodeLeased(node.node) ||
             ((node.tile != &target || node.node != ingress.pin) &&
              inputLocalReserved(*node.tile, node.node))))
            return false;
    }

    TerminalLeaseScope leases{ingress.nodes};
    for (const auto &node : ingress.nodes)
        terminalMask(*node.tile, node.type).setBit(node.node);
    leases.leased = true;
    return visitor(ingress);
}

// Enumerate bounded terminal ingress paths before handing one to the hop trace.
void Docking::visitBackwardTerminals(
    fpga::Tile &target, NodeMask pins, fpga::Coord source_hint,
    BackwardResolveIndex &index, std::ostream *decisions,
    BackwardTakeoffRoute &result, bool &stopped, size_t &remaining_expansions,
    const std::function<bool(const BackwardTerminalIngress &)> &visitor) const
{
    TerminalSearch typed_walk{this, visitor, remaining_expansions};
    // Preserve the compact ordinary terminal representation and its existing
    // angle/short-hop behavior before considering longer typed ingress chains.
    fullSearch(pins, 0, CB_MAX_NODES, [&](int pin)
    {
        const auto &entries = Docking::terminalEntries(*target.cb_type, pin);
        return fullSearch(0, entries.size(), [&](size_t entry_index)
        {
            const auto &entry = entries[entry_index];
            const auto *incoming = resolveBackwardSources(
                index, {target.coord.x, target.coord.y, entry.dst}, true);
            if ((!incoming || incoming->empty()) &&
                !target.incoming_dst_nodes.testBit(entry.dst))
                return false;

            BackwardTerminalIngress ingress{&target, entry.dst, pin};
            ingress.nodes.push_back({&target, fpga::CB_NODE_DST, entry.dst});
            ingress.nodes.push_back({&target, fpga::CB_NODE_LOCAL, pin});
            if (entry.joint >= 0)
                ingress.nodes.push_back({&target, fpga::CB_NODE_JOINT, entry.joint});
            if (entry.joint2 >= 0)
                ingress.nodes.push_back({&target, fpga::CB_NODE_JOINT, entry.joint2});
            fpga::Wire enter;
            enter.from = enter.to = target.coord;
            enter.local = entry.dst;
            enter.joint = entry.joint;
            enter.joint2 = entry.joint2;
            enter.pos = ROUTE_POS_TRANSIT;
            fpga::Wire endpoint;
            endpoint.type = fpga::Wire::WIRE_TILE_PIN;
            endpoint.from = endpoint.to = target.coord;
            endpoint.local = pin;
            endpoint.setPinDirection(fpga::TILE_PIN_INPUT);
            ingress.suffix = {enter, endpoint};
            return visitLeasedIngress(ingress, target, visitor);
        });
    });

    if (result.success || stopped)
        return;

    // Compact entries cover only short terminal paths. The bounded full
    // search enumerates longer ingress chains and hands each one to the trace.
    fullSearch(pins, 0, CB_MAX_NODES, [&](int pin)
    {
        return typed_walk.run(target, source_hint, index, decisions, result,
                              stopped, pin);
    });
}

// Visit the exact incoming physical arcs used by reverse tracing.
void visitBackwardPhysicalSources(
    BackwardResolveIndex &index, fpga::Coord at, fpga::CBNodeNameType type,
    int node, const fpga::RepairIncomingSourceVisitor &visit)
{
    if (type == fpga::CB_NODE_DST)
    {
        if (const auto *sources =
                resolveBackwardSources(index, {at.x, at.y, node}, true))
            fullSearch(0, sources->size(), [&](size_t at)
            {
                const auto &source = (*sources)[at];
                if (source.tile)
                    visit(source.tile->coord, fpga::CB_NODE_SRC, source.src);
                return false;
            });
    }

    const auto &locals = index.shared_cache ? index.shared_cache->local_incoming
                                            : index.local_incoming;
    const auto sources = locals.find({at.x, at.y, type, node});
    if (sources != locals.end())
        fullSearch(0, sources->second.size(), [&](size_t at)
        {
            const auto &source = sources->second[at];
            if (source.tile)
                visit(source.tile->coord, fpga::CB_NODE_LOCAL, source.local);
            return false;
        });
}

} // namespace pnr
