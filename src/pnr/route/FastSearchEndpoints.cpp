#include "RouteEndpoints.h"
#include "on_return.h"
#include "FastSearchTree.h"
#include "FastSearchReplacement.h"
#include "JumpDistance.h"
#include "EndpointNodeLease.h"
#include "RouteDiagnostic.h"
#include "RouteHelpers.h"
#include "Device.h"
#include "InputRepairBudget.h"
#include "RouteSearchBudget.h"
#include "RouteSearchStack.h"
#include "RoutePreemption.h"
#include "RouteSource.h"
#include "RouteTaskTiming.h"
#include "RouteTileVisit.h"
#include "Tile.h"
#include "TraceRouteBackward.h"
#include "TraceRouteCommon.h"
#include "TraceRouteForward.h"
#include "Wire.h"

#include <absl/container/flat_hash_map.h>
#include <absl/container/flat_hash_set.h>
#include <absl/container/inlined_vector.h>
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
static bool visitLandingEntriesByAngle(fpga::Tile &tile, int pin, fpga::Coord aim, const DirectionMasks *directions,
                                       absl::FunctionRef<bool(int)> allow,
                                       absl::FunctionRef<bool(const fpga::CBType::TerminalEntry &)> visit,
                                       absl::FunctionRef<bool()> stopped)
{
    auto &type = *tile.cb_type;
    type.ensureDerivedMasks();
    const auto &arrivals = type.dsts_reaching_local.get(pin).nodes;
    return visitDestinationsByAngle(type, directions, aim - tile.coord, arrivals, [&](int dst)
    {
        return allow(dst) && visitCompactLandingEntries(type, pin, dst, visit, stopped);
    }, stopped);
}
// Pass directly from each angle-ranked sink DST to its compact Landing paths.
// Called by reverseFastSearchToAnchor(), routeBackwardToTakeoff() and RouteEndpoints::visitBackwardTerminals().

namespace
{

constexpr int ROUTE_POS_SOURCE = 0;
constexpr int ROUTE_POS_TRANSIT = 1;
constexpr int ROUTE_POS_FORK = 2;

// One node or edge owned by its recursive call. Build a vector only when
// reporting a path through the existing public interfaces.
template <class T>
struct EndpointPathLink
{
    T value;
    const EndpointPathLink *parent;
    size_t size = parent ? parent->size + 1 : 1;

    // Append the parent chain first so the emitted wires follow route order.
    // Called by EndpointPathLink::appendInOrder(), ForwardJoinSearch::next().
    // Each parent supplies the preceding fragment, so emission must follow the ordered chain.
    void appendInOrder(std::vector<T> &path) const
    {
        if (parent)
            parent->appendInOrder(path);
        path.push_back(value);
    }
};

using Key = BackwardResolveKey;

using BackwardSource = BackwardResolveSource;

struct ReverseJoinOptions
{
    int max_depth = 5;
    int radius = fpga::ROUTE_DIAGNOSTIC_RADIUS;
    bool trace_backward_attempts = false;
    NodeMask reserved_terminal_joints{};
    BackwardResolveIndex *prebuilt_backward_index = nullptr;
    bool source_local = false;
    bool allow_takeoff_preemption = false;
    RouteSearchBudget *net_budget = nullptr;
    bool compact_pass = false;
    const fpga::Coord *forward_origin = nullptr;
    LandingDepartureCheck *departure_check = nullptr;
    mutable RouteSearchBudget::NodeProbeTimer probe_timer{};

    // Record when Landing can observe leases from the previous Forward hop.
    // Called by visitTypedLandingEntries() and reverseFastSearchToAnchor().
    void inspect(fpga::Coord tile) const
    {
        if (departure_check && departure_check->coord == tile)
            departure_check->inspected = true;
    }

    bool respectsForwardBounds(fpga::Coord from, fpga::Coord to, fpga::Coord sink) const
    {
        return !forward_origin ||
            (!jumpOvershootsTarget(*forward_origin, from, sink) &&
             !jumpOvershootsTarget(*forward_origin, to, sink) &&
             !jumpOvershootsTarget(from, to, sink));
    }
    // Apply the forward trace's original corridor and per-JUMP limit to a reverse proof.
    // Called by visitTypedLandingEntries(), admit_from() and mark_short_arrivals().

    bool stopped() const
    {
        return !net_budget->states_left ||
               InputRepairBudget::stopped() || probe_timer.expired(net_budget);
    }
    // Check the root state limit on every probe and sample the clock between expansions.
    // Called by expand(), reverseFastSearchToAnchor(), visitTypedLandingEntries() and fastSearchToLandingAnchor().

    bool expand() const
    {
        if (stopped() || !InputRepairBudget::expand())
            return false;
        --net_budget->states_left;
        return true;
    }
    // Charge every ingress state. Both roots start the clock before constructing these options.
    // Called by reverseFastSearchToAnchor() and visitTypedLandingEntries().
};

fpga::Wire typedEndpointEdge(const LocalSearchNode &from,
                            const LocalSearchNode &to);

// One anchor and the edge toward the sink, owned by the current call.
struct ReverseTraceHop
{
    fpga::Tile *tile;
    int dst;
    fpga::InternedString dst_wire;
    const ReverseTraceHop *toward_terminal = nullptr;
    fpga::Wire edge_to_terminal;
    std::span<const fpga::Wire> internal_edges;
    int depth = 0;
    const LocalNodePath *terminal_chain = nullptr;

    // Emit the accepted CB hops and the exact arcs into the mapped sink pin.
    // Called by ReverseTraceHop::suffix() and routeBackwardToTakeoff().
    // Each link describes a distinct programmable arc in route order.
    void appendSuffix(std::vector<fpga::Wire> &path) const
    {
        for (auto *hop = this; hop; hop = hop->toward_terminal)
        {
            for (auto *link = hop->terminal_chain; link && link->parent; link = link->parent)
                path.push_back(typedEndpointEdge(link->node, link->parent->node));
            path.insert(path.end(), hop->internal_edges.begin(), hop->internal_edges.end());
            if (!hop->toward_terminal)
                break;
            auto &edge = path.emplace_back(hop->edge_to_terminal);
            if (edge.type == fpga::Wire::WIRE_CROSSBAR && edge.jump >= 0)
                edge.src_wire_name = srcWireName(
                    *hop->tile, edge.pos == ROUTE_POS_SOURCE ? fpga::CB_NODE_LOCAL
                                                            : fpga::CB_NODE_DST,
                    edge.local, edge.jump, edge.joint, edge.from_wire_name);
        }
    }

    // Materialize the RouteEndpoints suffix and mark its physical arrivals.
    // Called by reverseFastSearchToAnchor() and routeBackwardToTakeoff().
    std::vector<fpga::Wire> suffix() const
    {
        std::vector<fpga::Wire> path;
        appendSuffix(path);
        markGraphArrivals(path);
        return path;
    }
};

bool suffixUsesDst(std::span<const fpga::Wire> suffix, fpga::Coord tile, int dst)
{
    for (const auto &wire : suffix)
    {
        if (wire.to != tile)
            continue;
        if (wire.type == fpga::Wire::WIRE_CROSSBAR && wire.dst == dst)
            return true;
        if (wire.type == fpga::Wire::WIRE_ROUTE_EDGE && wire.to_node_type == fpga::CB_NODE_DST &&
            wire.to_node == dst)
            return true;
    }
    return false;
}
// Distinguish an already routed DST from a temporary arrival in a completed candidate.
// Called by routeBackwardToTakeoff() and conflictsWithTakeoff() only when borrowing an occupied DST.
// Compact and typed JUMPs store the destination in different fields of each wire.

bool conflictsWithTakeoff(const BlockedTakeoff &cut, std::span<const fpga::Wire> suffix)
{
    if (suffixUsesDst(suffix, cut.anchor_tile, cut.anchor_dst))
        return true;
    const auto uses_joint = [&](int id) { return id >= 0 && (id == cut.joint || id == cut.joint2); };
    for (const auto &wire : suffix)
    {
        if (wire.from != cut.tile)
            continue;
        if (wire.type == fpga::Wire::WIRE_CROSSBAR &&
            (wire.jump == cut.src || uses_joint(wire.joint) || uses_joint(wire.joint2)))
            return true;
        if (wire.type == fpga::Wire::WIRE_ROUTE_EDGE &&
            ((wire.from_node_type == fpga::CB_NODE_SRC && wire.from_node == cut.src) ||
             (wire.from_node_type == fpga::CB_NODE_JOINT && uses_joint(wire.from_node))))
            return true;
    }
    return false;
}
// Reject preemption of a node temporarily leased by the candidate itself.
// Called by reverseFastSearchToAnchor() when reporting a complete occupied Takeoff.
// Validate the emitted wires only at a proposed cut, keeping each search step a mask check.

// Build the Crossbar and pin fragments for a mapped terminal entry.
// Called by RouteEndpoints::compactIngress(), reverseFastSearchToAnchor() and routeBackwardToTakeoff().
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

// Encode a directed transition between two typed RouteEndpoints nodes as a wire.
// Called by ForwardJoinSearch::next(), ForwardJoinSearch::visitJumps(), routeBackwardToTakeoff() and visitTypedLandingEntries().
fpga::Wire typedEndpointEdge(const LocalSearchNode &from,
                            const LocalSearchNode &to)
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

// Build the numeric hop needed to walk a backward RouteEndpoints path.
// Called by reverseFastSearchToAnchor() and routeBackwardToTakeoff().
fpga::Wire reverseTraceEdge(const BackwardSource &source, const ReverseTraceHop &anchor,
                       int node, int joint, int joint2, int position,
                       const fpga::InternedString &node_wire)
{
    fpga::Wire edge;
    edge.from = source.tile->coord;
    edge.to = anchor.tile->coord;
    edge.local = node;
    edge.jump = source.src;
    edge.route_jump = source.route_jump;
    edge.dst = anchor.dst;
    edge.joint = joint;
    edge.joint2 = joint2;
    edge.pos = position;
    edge.from_wire_name = node_wire;
    edge.dst_wire_name = anchor.dst_wire;
    return edge;
}

// Describe the occupied bridge on a RouteEndpoints edge for later preemption.
// Called by reverseFastSearchToAnchor().
BlockedTakeoff blockedTakeoffFromEdge(const fpga::Wire &edge,
                                     const fpga::CBState &state,
                                     bool allow_existing_dst)
{
    BlockedTakeoff blocker;
    blocker.valid = true;
    blocker.tile = edge.from;
    blocker.dst = edge.local;
    blocker.src = edge.jump;
    blocker.joint = edge.joint;
    blocker.joint2 = edge.joint2;
    blocker.anchor_tile = edge.to;
    blocker.anchor_dst = edge.dst;
    blocker.dst_busy = !allow_existing_dst && state.dst_busy.nodes.testBit(edge.local);
    blocker.src_busy = state.src_busy.nodes.testBit(edge.jump);
    blocker.joint_busy = state.joint_busy.nodes.testBit(edge.joint);
    blocker.joint2_busy = state.joint_busy.nodes.testBit(edge.joint2);
    return blocker;
}

bool visitWithLandingLeases(const LocalNodePath &path,
                              absl::FunctionRef<bool()> visit)
{
    auto &mask = RouteEndpoints::terminalMask(*path.node.tile, path.node.type);
    const EndpointNodeLease lease{mask, path.node.node};
    return path.parent ? visitWithLandingLeases(*path.parent, visit) : visit();
}
// Hold the input LOCAL and every intermediate node while tracing back from the DST.
// Called by visitTypedLandingEntries() and recursively for each preceding node.

bool visitTypedLandingEntries(fpga::Tile &tile, int pin,
                                const ReverseJoinOptions &options,
                                absl::FunctionRef<bool(const ReverseTraceHop &)> visit,
                                uint8_t unleased_target_visits,
                                const NodeMask *exact_arrivals, LocalSearchDepth depth)
{
    using namespace fpga;
    const auto enter = [&](const LocalNodePath &path)
    {
        if (options.stopped())
            return SearchStep::done;
        const auto &node = path.node;
        if (node.type == CB_NODE_DST)
        {
            const auto *first = path.parent;
            const bool compact = node.tile == &tile && path.size <= 4 && first &&
                (!first->parent || (first->node.type == CB_NODE_JOINT &&
                    (!first->parent->parent || first->parent->node.type == CB_NODE_JOINT)));
            if (exact_arrivals ? !exact_arrivals->testBit(node.node) : compact)
                return SearchStep::stop;
            Wire endpoint;
            endpoint.type = Wire::WIRE_TILE_PIN;
            endpoint.from = endpoint.to = tile.coord;
            endpoint.local = pin;
            endpoint.pos = ROUTE_POS_TRANSIT;
            endpoint.setPinDirection(TILE_PIN_INPUT);
            const ReverseTraceHop arrival{node.tile, node.node, dstName(*node.tile, node.node),
                nullptr, {}, std::span<const Wire>{&endpoint, 1}, static_cast<int>(path.size - 2), &path};
            return visitWithLandingLeases(*first, [&] { return visit(arrival); })
                       ? SearchStep::done : SearchStep::stop;
        }

        if (path.parent)
        {
            if (!options.expand())
                return SearchStep::done;
            countRouteSearchExpansion(RouteSearchEngine::backward_join);
        }

        return SearchStep::expand;
    };
    const auto available = [&](const LocalNodePath &path, const LocalSearchNode &node)
    {
        auto &owner = *node.tile;
        if (!options.respectsForwardBounds(owner.coord, path.node.tile->coord, tile.coord))
            return false;
        options.inspect(owner.coord);
        if (node.type == CB_NODE_DST)
            return true;
        if (!depth.allows(path.size))
            return false;
        if (RouteEndpoints::terminalMask(owner, node.type).testBit(node.node))
            return false;
        if (node.type == CB_NODE_LOCAL)
            return !owner.isPinNodeLeased(node.node) && !inputLocalReserved(owner, node.node);
        if (node.type == CB_NODE_JOINT)
            return !(node.tile == &tile ? options.reserved_terminal_joints
                                       : packedInputJointReservations(owner)).testBit(node.node);
        return node.type == CB_NODE_SRC;
    };
    const auto stopped = [&] { return options.stopped(); };
    const LocalPathSearch search{
        .target = tile.coord,
        .radius = exact_arrivals ? 0 : options.radius,
        .incoming = options.prebuilt_backward_index,
        .enter = enter,
        .available = available,
        .exhausted = [](const LocalNodePath &) {},
        .count_root = false,
        .stopped = stopped,
        .root_reserved_joints = &options.reserved_terminal_joints,
        .unleased_target_visits = unleased_target_visits,
        .check_joint_deadends = exact_arrivals == nullptr,
        .interrupted = options.departure_check ? &options.departure_check->interrupted : nullptr};
    const LocalNodePath root{{&tile, CB_NODE_LOCAL, pin}, nullptr};
    return searchLocalPaths(search, root);
}
// Walk live typed arcs to a Landing entry or an exact mapped anchor in the sink Crossbar.
// Called by reverseFastSearchToAnchor() and routeBackwardToTakeoff().

ReverseJoinResult reverseFastSearchToAnchor(fpga::Tile &anchor_tile, int anchor_node,
                                const std::string &anchor_wire,
                                fpga::Tile &target_tile, NodeMask pin_nodes,
                                const ReverseJoinOptions &options)
{
    ReverseJoinResult result;
    if (!anchor_tile.cb_type || !target_tile.cb_type || anchor_node < 0 ||
        pin_nodes == NodeMask{})
        return result;

    options.inspect(anchor_tile.coord);
    options.inspect(target_tile.coord);
    const bool can_depart_by_src = options.source_local || options.allow_takeoff_preemption ||
                                   hasFreeDstDepartureSrc(anchor_tile, anchor_node);
    const bool can_ground_through_locals = &anchor_tile == &target_tile ||
                                          !anchor_tile.cb_type->local_by_local.values.empty();
    const bool shared_anchor = RouteTileVisit::visits(anchor_tile) != 0;
    const RouteTileVisit target_visit{
        shared_anchor && &anchor_tile == &target_tile ? nullptr : &target_tile};
    if (!target_visit.accepted)
    {
        ++result.tile_visit_reject_count;
        return result;
    }

    auto &index = *options.prebuilt_backward_index;
    const auto anchor_type = options.source_local ? fpga::CB_NODE_LOCAL : fpga::CB_NODE_DST;
    constexpr int switch_distance = fpga::ROUTE_DIRECTION_SWITCH_DISTANCE;
    const bool anchor_in_sink_window = withinSearchWindow(anchor_tile.coord, target_tile.coord, switch_distance);
    const auto sources_for = [&](const fpga::Tile &tile, int dst)
    {
        const auto sources = resolveBackwardSources(
            index, {tile.coord.x, tile.coord.y, dst}, true);
        result.backward_mapping_scan_count = index.mapping_scan_count;
        result.backward_mapping_reaches_count = index.mapping_reaches_count;
        return sources;
    };
    // Resolve physical predecessors and report shared index work for this DST.
    // Called by the compact, typed and recursive Landing probes.

    const auto remember = [&](const ReverseTraceHop &node, const char *reason)
    {
        if (!options.trace_backward_attempts)
            return;
        const auto *root = &node;
        const auto seed = [&](const auto &self, const ReverseTraceHop &hop) -> int
        {
            return hop.toward_terminal ? self(self, *hop.toward_terminal) : hop.dst;
        };

        result.backward_attempts.push_back({seed(seed, *root), reason, node.suffix()});
    };

    const auto same_boundary = [](const BlockedTakeoff &a,
                                  const BlockedTakeoff &b)
    {
        return a.tile == b.tile && a.dst == b.dst && a.src == b.src &&
               a.joint == b.joint && a.joint2 == b.joint2 &&
               a.anchor_tile == b.anchor_tile && a.anchor_dst == b.anchor_dst;
    };

    const auto report_blocker = [&](BlockedTakeoff proof)
    {
        const auto recent = recentSearchEntries(result.blocked_bridges);
        const auto old = std::find_if(recent.begin(), recent.end(),
                                      [&](const auto &candidate)
                                      { return same_boundary(proof, candidate); });
        if (old == recent.end())
            result.blocked_bridges.push_back(std::move(proof));
    };

    const auto finish = [&](const ReverseTraceHop &node, bool blocked_terminal,
                            const BlockedTakeoff *blocker = nullptr)
    {
        auto path = node.suffix();
        if (!combinatorialRouteVisitsValid(path))
            return false;
        remember(node, "meet");
        if (blocker)
        {
            if (conflictsWithTakeoff(*blocker, std::span{path}.subspan(1)))
            {
                ++result.backward_seen_reject_count;
                return false;
            }
            BlockedTakeoff proof = *blocker;
            proof.joins_frontiers = true;
            proof.backward_suffix = std::move(path);
            report_blocker(std::move(proof));
            return false;
        }

        if (blocked_terminal)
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

    const auto admit_from = [&](const ReverseTraceHop &node,
                                const BackwardSource &source)
    {
        if (!source.tile || !source.tile->cb_type)
            return false;
        if (!options.respectsForwardBounds(source.tile->coord, node.tile->coord, target_tile.coord))
            return false;
        const auto overshoots_axis = [](int from, int to, int anchor)
        {
            constexpr int allowance = fpga::ROUTE_DIRECTION_SWITCH_DISTANCE;
            if (to - anchor > allowance)
                return from <= anchor || to > from;
            if (anchor - to > allowance)
                return from >= anchor || to < from;
            return false;
        };
        // Check crossings and continued outward movement on one axis.
        // Called by admit_from() for both coordinates of the reverse JUMP.
        const auto from = node.tile->coord;
        const auto to = source.tile->coord;
        const auto anchor = anchor_tile.coord;
        const bool within_anchor = !overshoots_axis(from.x, to.x, anchor.x) &&
                                   !overshoots_axis(from.y, to.y, anchor.y);
        if (!within_anchor && !(anchor_in_sink_window &&
            withinSearchWindow(from, target_tile.coord, switch_distance) &&
            withinSearchWindow(to, target_tile.coord, switch_distance)))
            return false;
        options.inspect(to);
        return true;
    };
    // Keep reverse Landing JUMPs inside the sink window or within the anchor's overshoot allowance.
    // Called by try_anchor() and the recursive Landing walk.

    size_t hop_limit = 0;
    bool depth_cutoff = false;
    const auto try_anchor = [&](const ReverseTraceHop &node,
                                std::span<const BackwardSource> sources,
                                bool blocked_terminal, bool busy_anchor = false,
                                bool only_free = false)
    {
        const bool may_preempt = !only_free && options.allow_takeoff_preemption && !blocked_terminal;
        const auto attach = [&](const BackwardSource &source, CrossbarTransit)
        {
            if (source.tile != &anchor_tile || !admit_from(node, source) ||
                (!may_preempt && anchor_tile.cb.src_busy.nodes.testBit(source.src)))
                return false;
            const RouteTileVisit visit{
                shared_anchor || source.tile == node.tile ? nullptr : source.tile};
            if (!visit.accepted)
            {
                ++result.tile_visit_reject_count;
                return false;
            }

            int joint2 = -1;
            const int joint = selectPreferredJointToSrc(
                anchor_tile, anchor_type, anchor_node, source.src, joint2, may_preempt);
            if (joint == -2)
            {
                if (options.source_local || busy_anchor ||
                    anchor_tile.cb.src_busy.nodes.testBit(source.src))
                    return false;
                const int local = findLandingLocalRelay(anchor_tile, anchor_node, source.src);
                if (local < 0 || !LocalSearchDepth{hop_limit, &depth_cutoff}.allows(node.depth + 2))
                    return false;
                const LocalSearchNode relay{&anchor_tile, fpga::CB_NODE_LOCAL, local};
                const LocalSearchNode departure{&anchor_tile, fpga::CB_NODE_SRC, source.src};
                const std::array internal{
                    typedEndpointEdge({&anchor_tile, anchor_type, anchor_node}, relay),
                    typedEndpointEdge(relay, departure)};
                auto jump = typedEndpointEdge(departure, {node.tile, fpga::CB_NODE_DST, node.dst});
                jump.route_jump = source.route_jump;
                jump.dst_wire_name = node.dst_wire;
                const ReverseTraceHop start{&anchor_tile, anchor_node, anchor_wire,
                    &node, jump, internal, node.depth + 2};
                return finish(start, blocked_terminal);
            }
            const int next_depth = node.depth + 1 + (joint >= 0) + (joint2 >= 0);
            if (!LocalSearchDepth{hop_limit, &depth_cutoff}.allows(next_depth))
                return false;
            const int pos = options.source_local ? ROUTE_POS_SOURCE : ROUTE_POS_TRANSIT;
            const auto edge = reverseTraceEdge(source, node, anchor_node, joint, joint2,
                                          pos, anchor_wire);
            const ReverseTraceHop start{&anchor_tile, anchor_node, anchor_wire,
                                   &node, edge, {}, next_depth};
            if (!busy_anchor && canUsePhysicalJump(anchor_tile.cb, anchor_node, source.src,
                                                    joint, joint2, true))
                return finish(start, blocked_terminal);
            if (!may_preempt)
                return false;
            const auto cut = blockedTakeoffFromEdge(edge, anchor_tile.cb, true);
            return finish(start, false, &cut);
        };
        // Try one physical source at the exact retained anchor.
        // Called by visitIncomingJumpsByAngle() for this reverse hop.
        return visitIncomingJumpsByAngle({.indexed_sources = sources, .arrival = node.tile->coord},
                                  anchor_tile.coord - node.tile->coord, attach, [&] { return options.stopped(); });
    };
    // Attach the exact sink arrival to the anchor and prove any allowed occupied Takeoff.
    // Called by the nearby, typed, and recursive Landing probes.

    const auto expand = [&](const ReverseTraceHop &node)
    {
        if (!options.expand())
            return false;
        countRouteSearchExpansion(RouteSearchEngine::backward_join);
        if (!node.toward_terminal)
        {
            const auto recent = recentSearchEntries(result.backward_frontier);
            if (std::none_of(recent.begin(), recent.end(), [&](const auto &item)
                { return item.coord == node.tile->coord && item.dst == node.dst; }))
                result.backward_frontier.push_back({node.tile->coord, node.dst, node.depth});
        }

        return true;
    };

    const auto walk = [&](const auto &self, const ReverseTraceHop &node,
                          bool blocked_terminal) -> bool
    {
        if (!expand(node))
            return true;
        if (!node.toward_terminal && !options.source_local &&
            node.tile == &anchor_tile && node.dst == anchor_node &&
            finish(node, blocked_terminal))
            return true;
        if (static_cast<size_t>(node.depth) >= hop_limit)
        {
            depth_cutoff = true;
            remember(node, "depth_limit");
            return false;
        }

        const auto sources = sources_for(*node.tile, node.dst);
        if (!sources)
        {
            remember(node, "no_incoming");
            return false;
        }

        const bool marked = node.tile->cb.dst_deadend.nodes.testBit(node.dst);

        if (try_anchor(node, *sources, blocked_terminal))
            return true;

        if (marked)
            return false;
        if (static_cast<size_t>(node.depth + 1) == hop_limit)
        {
            // The exact anchor was tested above. Deepen only if a transit DST can feed an incoming SRC.
            depth_cutoff = depth_cutoff || std::ranges::any_of(*sources, [&](const auto &source)
            {
                if (!admit_from(node, source) || source.tile->cb.src_busy.nodes.testBit(source.src))
                    return false;
                source.tile->cb_type->ensureDerivedMasks();
                auto predecessors = source.tile->cb_type->dsts_reaching_src.get(source.src).nodes;
                if (!options.allow_takeoff_preemption || blocked_terminal)
                    predecessors &= ~source.tile->cb.dst_busy.nodes;
                return predecessors != NodeMask{};
            });
            return false;
        }
        const auto follow_source = [&](const BackwardSource &source, CrossbarTransit)
        {
            if (!admit_from(node, source))
                return false;
            auto &tile = *source.tile;
            if (tile.cb.src_busy.nodes.testBit(source.src))
                return false;
            const RouteTileVisit entrance{node.tile == &tile ? nullptr : &tile};
            if (!entrance.accepted)
            {
                ++result.tile_visit_reject_count;
                return false;
            }

            tile.cb_type->ensureDerivedMasks();
            auto dsts = tile.cb_type->dsts_reaching_src.get(source.src).nodes;
            if (dsts == NodeMask{})
                ++result.backward_missing_prev_dst_count;
            const auto *directions = index.incomingDirections(tile);
            const auto offset = anchor_tile.coord - tile.coord;
            // The first rejected predecessor may still request a deeper STEP.
            // Once that is known, discard whole groups that cannot be used
            // at this depth. Detailed tracing still visits each rejection.
            if (depth_cutoff && !options.trace_backward_attempts)
            {
                if (!options.allow_takeoff_preemption || blocked_terminal)
                    dsts &= ~tile.cb.dst_busy.nodes;
                if (static_cast<size_t>(node.depth + 2) == hop_limit && index.device && directions)
                {
                    // Only one JUMP can precede this one. The direction mask is
                    // a superset. visit_dst still checks the exact source Tile.
                    dsts &= directions->get(fpga::CBType::hopDirectionIndex(offset)).nodes;
                }
                if (dsts == NodeMask{})
                    return false;
            }
            const auto visit_dst = [&](int dst)
            {
                if (!options.source_local && &tile == &anchor_tile && dst == anchor_node)
                    return false;
                if (tile.cb.dst_busy.nodes.testBit(dst) &&
                    (!options.allow_takeoff_preemption || blocked_terminal))
                {
                    ++result.backward_busy_reject_count;
                    return false;
                }

                int joint2 = -1;
                const int joint = selectPreferredJointToSrc(tile, fpga::CB_NODE_DST, dst,
                    source.src, joint2, options.trace_backward_attempts);
                if (joint == -2)
                {
                    ++result.backward_busy_reject_count;
                    return false;
                }

                // With one JUMP left, only a physical departure from the anchor
                // can join this DST. Keep deeper passes eligible for other paths.
                const int next_depth = node.depth + 1 + (joint >= 0) + (joint2 >= 0);
                if (!LocalSearchDepth{hop_limit, &depth_cutoff}.allows(next_depth + 1))
                    return false;
                if (static_cast<size_t>(next_depth + 1) == hop_limit)
                {
                    const auto incoming = sources_for(tile, dst);
                    if (!incoming)
                        return false;
                    if (std::ranges::none_of(*incoming, [&](const auto &candidate)
                        { return candidate.tile == &anchor_tile; }))
                    {
                        depth_cutoff |= !tile.cb.dst_deadend.nodes.testBit(dst);
                        return false;
                    }
                }

                const auto name = dstName(tile, dst);
                const auto edge = reverseTraceEdge(source, node, dst, joint, joint2,
                                              ROUTE_POS_TRANSIT, name);
                const ReverseTraceHop next{&tile, dst, name, &node, edge, {}, next_depth};
                if (!canUsePhysicalJump(tile.cb, dst, source.src, joint, joint2))
                {
                    ++result.backward_busy_reject_count;
                    remember(next, "busy_transit");
                    // Only the first Takeoff anchor may use an occupied DST.
                    if (options.allow_takeoff_preemption && !blocked_terminal &&
                        tile.cb.dst_busy.nodes.testBit(dst) &&
                        canUsePhysicalJump(tile.cb, dst, source.src, joint, joint2, true))
                        if (const auto previous = sources_for(*next.tile, next.dst))
                            try_anchor(next, *previous, false, true);
                    return false;
                }

                const EndpointNodeLease departure{tile.cb.src_busy.nodes, source.src};
                const EndpointNodeLease arrival{tile.cb.dst_busy.nodes, dst};
                const EndpointNodeLease relay{tile.cb.joint_busy.nodes, joint};
                const EndpointNodeLease first_relay{tile.cb.joint_busy.nodes, joint2};
                ++result.backward_push_count;
                return self(self, next, blocked_terminal);
            };
            // Recurse only through a physically usable predecessor of this SRC.
            // Called by visitDestinationsByAngle() while the incoming JUMP remains on the stack.
            return visitDestinationsByAngle(*tile.cb_type, directions, offset, dsts, visit_dst,
                                      [&] { return options.stopped(); });
        };
        // Test the next upstream Crossbar and recurse immediately from its selected DST.
        // Called by visitIncomingJumpsByAngle() for reverse Landing.
        return visitIncomingJumpsByAngle({.indexed_sources = *sources, .arrival = node.tile->coord},
                                  anchor_tile.coord - node.tile->coord, follow_source,
                                  [&] { return options.stopped(); });
    };
    // Search toward the exact anchor and deepen only while a transit predecessor can extend the trace.
    // Called by terminals(), long_entries() and recursively by the Landing walk.

    const auto compact_entry = [&](int pin, const auto &entry, bool occupied_pass)
    {
        if (!terminalEntryAvoidsReservedJoints(entry.joint, entry.joint2,
                                               options.reserved_terminal_joints))
            return false;
        const bool same_anchor = !options.source_local && &target_tile == &anchor_tile &&
                                 entry.dst == anchor_node;
        const bool busy_dst = target_tile.cb.dst_busy.nodes.testBit(entry.dst) && !same_anchor;
        const bool busy_joint = !terminalEntryAvoidsReservedJoints(
            entry.joint, entry.joint2, target_tile.cb.joint_busy.nodes);
        if ((busy_dst || busy_joint) != occupied_pass)
            return false;
        const int landing_depth = (entry.joint >= 0) + (entry.joint2 >= 0);
        if (!LocalSearchDepth{hop_limit, &depth_cutoff}.allows(landing_depth))
            return false;
        const auto wires = terminalWires(target_tile, pin, entry);
        const ReverseTraceHop root{&target_tile, entry.dst, wires.front().dst_wire_name,
                                   nullptr, {}, wires, landing_depth};
        const EndpointNodeLease input{target_tile.cb.local_busy.nodes, pin};
        const EndpointNodeLease arrival{target_tile.cb.dst_busy.nodes, entry.dst};
        const EndpointNodeLease relay{target_tile.cb.joint_busy.nodes, entry.joint};
        const EndpointNodeLease first_relay{target_tile.cb.joint_busy.nodes, entry.joint2};
        if (busy_dst && !busy_joint && options.allow_takeoff_preemption)
            if (const auto incoming = sources_for(target_tile, entry.dst))
                try_anchor(root, *incoming, false, true);
        if (!occupied_pass || !result.blocked_terminal_reachable)
            walk(walk, root, occupied_pass);
        return result.success || options.stopped();
    };
    // Offer each compact landing entry to the ordinary reverse trace.
    // Called first for free entries and then to prove occupied candidates.

    const auto visit_compact_entries = [&](bool occupied, const NodeMask *arrivals = nullptr)
    {
        return visitSearchNodes(*target_tile.cb_type, fpga::CB_NODE_LOCAL, pin_nodes, [&](int pin)
        {
            if (target_tile.isPinNodeLeased(pin) || target_tile.cb.local_busy.nodes.testBit(pin))
                return false;
            return visitLandingEntriesByAngle(target_tile, pin, anchor_tile.coord, index.incomingDirections(target_tile),
                [&](int dst) { return !arrivals || arrivals->testBit(dst); },
                [&](const auto &entry) { return compact_entry(pin, entry, occupied); },
                [&] { return options.stopped() || result.success; });
        });
    };
    // Enumerate mapped inputs with different compact ingress arcs.
    // Called by the reverse root before typed Landing and after free search.

    const auto visit_free_entries = [&](const NodeMask *arrivals = nullptr, bool skip_compact = false)
    {
        if (!skip_compact)
            visit_compact_entries(false, arrivals);
        if (options.compact_pass && !arrivals)
            return;
        if (result.success || options.stopped() || !(can_depart_by_src || can_ground_through_locals))
            return;
        visitSearchNodes(*target_tile.cb_type, fpga::CB_NODE_LOCAL, pin_nodes, [&](int pin)
        {
            if (target_tile.isPinNodeLeased(pin) || target_tile.cb.local_busy.nodes.testBit(pin))
                return false;
            const auto visit_ingress = [&](const ReverseTraceHop &root)
            {
                if (root.tile->cb.dst_busy.nodes.testBit(root.dst) &&
                    (options.source_local || root.tile != &anchor_tile || root.dst != anchor_node))
                    return false;
                const EndpointNodeLease arrival{root.tile->cb.dst_busy.nodes, root.dst};
                return walk(walk, root, false);
            };
            // A different Tile needs at least one JUMP before this local suffix.
            const size_t required_jump = &anchor_tile != &target_tile || options.source_local;
            if (!LocalSearchDepth{hop_limit, &depth_cutoff}.allows(required_jump))
                return false;
            return visitTypedLandingEntries(target_tile, pin, options,
                visit_ingress, target_visit.tile ? 1 : 0, arrivals,
                {hop_limit - required_jump, &depth_cutoff});
        });
    };
    // Search free sink entries, leaving unrestricted typed chains to the deeper Takeoff pass.
    // Called by the short arrival checks and the iterative reverse join.

    constexpr int short_hop_limit = 2;
    // Two screened JUMPs can require an intermediate node at the sink.
    const bool bounded_short_proof = options.max_depth <= short_hop_limit + 1;
    const bool complete_index = index.completeTopology() && index.jumpsStayOnRoutingTiles();
    constexpr int screen_diameter = 2 * switch_distance + 1;
    NodeMask last_departure_tiles;
    std::array<std::optional<NodeMask1024>, screen_diameter * screen_diameter> checked_arrivals;
    absl::flat_hash_map<const fpga::Tile *, NodeMask> checked_relay_sources;
    const auto departure_bit = [&](const fpga::Tile &tile)
    {
        const auto at = tile.coord - anchor_tile.coord;
        return (at.x + switch_distance) * screen_diameter + at.y + switch_distance;
    };
    // Locate a Tile inside the third-JUMP screen's bounded window.
    // Called by mark_last_departures() and mark_short_arrivals().

    RouteSearchBudget::PeriodicProbeTimer<512> screen_timer;
    const auto screen_stopped = [&]
    {
        return !options.net_budget->states_left || InputRepairBudget::stopped() ||
               screen_timer.expired(options.net_budget);
    };
    // Sample the clock across read-only mask probes. Expansion and root checks stay independent.
    // Called by the forward and backward scans in mark_last_departures() and mark_short_arrivals().

    const auto mark_last_departures = [&]
    {
        if (!complete_index)
            return;
        const auto *directions = index.incomingDirections(target_tile);
        if (!directions)
            return;
        NodeMask sink_arrivals;
        for (const auto &[direction, dsts] : directions->values)
            sink_arrivals |= dsts.nodes;
        sink_arrivals &= ~target_tile.cb.dst_busy.nodes;
        const auto heading = anchor_tile.coord - target_tile.coord;
        visitDestinationsByAngle(*target_tile.cb_type, directions, heading, sink_arrivals, [&](int dst)
        {
            return visitIncomingJumpsByAngle(TraceRouteBackward::incomingJumps(index, target_tile, dst),
                                      heading, [&](const auto &source, CrossbarTransit)
            {
                if (withinSearchWindow(source.tile->coord, anchor_tile.coord, switch_distance) &&
                    !source.tile->cb.src_busy.nodes.testBit(source.src) &&
                    options.respectsForwardBounds(source.tile->coord, target_tile.coord, target_tile.coord))
                    last_departure_tiles.setBit(departure_bit(*source.tile));
                return false;
            }, screen_stopped);
        }, screen_stopped);
    };
    // Find Crossbars with a free, resolved final JUMP to the sink.
    // Called before the three-JUMP screen when the incoming index is complete.
    // Each mapped SRC can resolve to several independently leased sink DSTs.

    const auto can_cover_distance = [&](fpga::Coord from, size_t jumps)
    {
        if (!complete_index)
            return true;
        const auto delta = target_tile.coord - from;
        const auto span = index.device->maximum_jump_span;
        return std::abs(delta.x) <= int(jumps) * span.x &&
               std::abs(delta.y) <= int(jumps) * span.y;
    };
    // Apply physical displacement limits only when all JUMPs are indexed.
    // Called by mark_short_arrivals() before descending to an intermediate Tile.

    const auto mark_short_arrivals = [&](const auto &self, fpga::Tile &tile,
                                         fpga::CBNodeNameType kind, int node,
                                         size_t remaining, NodeMask &arrivals) -> void
    {
        if (hop_limit > short_hop_limit)
        {
            if (remaining == 1)
            {
                const int position = departure_bit(tile);
                if (complete_index && !last_departure_tiles.testBit(position))
                    return;
                // A final departure uses the same live arcs regardless of the preceding JUMPs.
                tile.cb_type->ensureDerivedMasks();
                const int bit = tile.cb_type->bankNodeNumber(kind, node);
                if (bit >= 0)
                {
                    auto &checked = checked_arrivals[position];
                    if (!checked)
                        checked.emplace();
                    if (checked->testBit(bit))
                        return;
                    checked->setBit(bit);
                }
            }
            if (!options.expand())
                return;
            countRouteSearchExpansion(RouteSearchEngine::backward_join);
        }

        const auto &crossbar = *tile.cb_type;
        const bool anchored_dst = &tile == &anchor_tile && kind == fpga::CB_NODE_DST && node == anchor_node;
        const auto visit_departure = [&](int src)
        {
            visitForwardJumpTargets(fpga::Device::current(), tile, src, [&](const fpga::TileJumpTarget &anchor)
            {
                if (!options.respectsForwardBounds(tile.coord, anchor.tile->coord, target_tile.coord))
                    return false;
                options.inspect(anchor.tile->coord);
                if (anchor.tile->cb.dst_busy.nodes.testBit(anchor.dst_node))
                    return false;
                if (anchor.tile == &target_tile)
                    arrivals.setBit(anchor.dst_node);
                else if (remaining > 1 && can_cover_distance(anchor.tile->coord, remaining - 1) &&
                         (withinSearchWindow(anchor.tile->coord,
                             anchor_tile.coord, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE) ||
                         (bounded_short_proof && withinSearchWindow(anchor.tile->coord,
                             target_tile.coord, fpga::ROUTE_DIRECTION_SWITCH_DISTANCE))))
                    self(self, *anchor.tile, fpga::CB_NODE_DST, anchor.dst_node,
                         remaining - 1, arrivals);
                return false;
            }, screen_stopped);
        };
        // Collect mapped sink arrivals or follow a free JUMP to the next short-search depth.
        // Called by mark_short_arrivals() for each eligible departure SRC.
        // Resolve each physical mapping because different arrivals have separate live leases.
        if (remaining == 1)
        {
            // Check only the SRCs which resolve to the destination Tile.
            // Called by the indexed and explicit last-JUMP scans below.
            const auto can_reach_source = [&](int src)
            {
                return canReachLandingSource(tile, kind, node, src, anchored_dst);
            };
            if (complete_index)
            {
                if (!options.respectsForwardBounds(tile.coord, target_tile.coord, target_tile.coord))
                    return;
                const auto offset = tile.coord - target_tile.coord;
                const auto direction = fpga::CBType::hopDirectionIndex(offset);
                const auto &target_crossbar = *target_tile.cb_type;
                const auto &direction_arrivals = target_crossbar.incoming_dsts_by_direction.get(direction).nodes;
                if (direction_arrivals != NodeMask{})
                    options.inspect(target_tile.coord);
                const auto available = direction_arrivals & ~(target_tile.cb.dst_busy.nodes | arrivals);
                visitDestinationsByAngle(target_crossbar, nullptr, offset, available, [&](int dst)
                {
                    if (visitIncomingJumpsByAngle(TraceRouteBackward::incomingJumps(index, target_tile, dst),
                                           offset, [&](const auto &source, CrossbarTransit)
                        {
                            return source.tile == &tile && !tile.cb.src_busy.nodes.testBit(source.src) &&
                                   can_reach_source(source.src);
                        }, screen_stopped))
                        arrivals.setBit(dst);
                    return false;
                }, screen_stopped);
                return;
            }
            const auto sources = shortLandingSources(tile, kind, node, anchored_dst);
            visitSourcesByAngle(crossbar, target_tile.coord - tile.coord, sources, [&](int src)
            {
                return visitForwardJumpTargets(fpga::Device::current(), tile, src, [&](const auto &jump)
                {
                    if (jump.tile == &target_tile && options.respectsForwardBounds(tile.coord,
                            target_tile.coord, target_tile.coord))
                    {
                        options.inspect(target_tile.coord);
                        if (!target_tile.cb.dst_busy.nodes.testBit(jump.dst_node) && can_reach_source(src))
                            arrivals.setBit(jump.dst_node);
                    }
                    return false;
                }, screen_stopped);
            }, screen_stopped);
            // Check actual resolved arrivals when the fixture lacks a complete reverse index.
            // Called by the last-JUMP check in mark_short_arrivals().
            return;
        }
        auto sources = shortLandingSources(tile, kind, node, anchored_dst);
        if (hop_limit == 3 && remaining == 2)
        {
            // Each incoming DST has its own reachable SRCs. Once reached, a SRC
            // has the same targets for every entry during this read-only screen.
            auto &checked = checked_relay_sources[&tile];
            sources &= ~checked;
            if (sources == NodeMask{})
                return;
            checked |= sources;
        }
        visitSourcesByAngle(crossbar, target_tile.coord - tile.coord, sources, [&](int src)
        {
            if (!crossbar.dst_by_src.get(src).empty())
                visit_departure(src);
            return false;
        }, screen_stopped);
    };
    // Collect sink DSTs reachable from the anchor within the remaining short JUMPs.
    // Called before broad reverse Landing and recursively for short continuations.
    // A single SRC can resolve to several physical anchors with distinct leases.

    NodeMask short_arrivals;
    size_t screened_depth = 0;
    if (bounded_short_proof || anchor_in_sink_window)
    {
        if (!options.source_local && &anchor_tile == &target_tile)
            short_arrivals.setBit(anchor_node);
        // Screen one additional relay before opening an unrestricted STEP pass.
        const size_t arrival_limit = short_hop_limit + (anchor_in_sink_window && !options.compact_pass);
        const size_t short_limit = std::min<size_t>(arrival_limit, options.max_depth);
        screened_depth = short_limit;
        for (hop_limit = 0; hop_limit <= short_limit && !result.success && !options.stopped(); ++hop_limit)
        {
            if (hop_limit > short_hop_limit)
                mark_last_departures();
            if (hop_limit > 0)
                mark_short_arrivals(mark_short_arrivals, anchor_tile, anchor_type,
                                    anchor_node, hop_limit, short_arrivals);
            if (short_arrivals != NodeMask{})
                visit_free_entries(&short_arrivals);
        }
    }

    const auto search_depth = [&](size_t limit, bool &cutoff)
    {
        hop_limit = limit;
        // A short JUMP sequence can still need a deeper local Landing.
        // Recheck its exact arrivals before opening disconnected alternatives.
        depth_cutoff = false;
        if (limit > screened_depth && short_arrivals != NodeMask{})
            visit_free_entries(&short_arrivals);
        const bool skip_compact = anchor_in_sink_window && limit <= screened_depth;
        depth_cutoff |= skip_compact;
        if (!result.success && !options.stopped())
            visit_free_entries(nullptr, skip_compact);
        cutoff = depth_cutoff;
        return result.success;
    };
    // Check the compact and typed entries once at the current STEP limit.
    // Called by iterativeFastSearch() after checking the anchor's short arrivals.
    if (!result.success && !options.stopped())
        iterativeFastSearch(target_tile.coord, anchor_tile.coord, options.max_depth,
                            search_depth, [&] { return options.stopped(); });
    if (!result.success && !options.stopped() && !options.compact_pass)
    {
        hop_limit = std::max(hop_limit, std::min<size_t>(options.max_depth,
                              fastSearchStep(target_tile.coord, anchor_tile.coord)));
        visit_compact_entries(true);
    }
    if (!result.success && options.stopped())
    {
        // A budget stop can leave a free sink entry untried.
        result.blocked_bridges.clear();
        result.blocked_terminal_reachable = false;
        result.blocked_terminal_fragments.clear();
    }

    return result;
}
// Prove Landing to a forward anchor through compact and typed entries under stepped depth limits.
// Called by fastSearchToLandingAnchor().

// A single forward search joins one mapped driver Tile to an existing suffix.
struct ForwardJoinSearch
{
    using Path = EndpointPathLink<fpga::Wire>;
    fpga::Tile &driver;
    fpga::Tile &anchor;
    int anchor_dst;
    int overshoot_tiles;
    const BackwardTakeoffCancel *cancel;
    std::vector<fpga::Wire> &prefix;
    const TakeoffPathAccept &accept_prefix;
    const TakeoffPathAccept &finish_prefix;
    bool shared_anchor;
    RouteSearchBudget *net_budget;
    size_t max_hops;
    bool &depth_cutoff;
    absl::FunctionRef<bool(fpga::Tile &, int)> may_reach_anchor;
    mutable RouteSearchBudget::NodeProbeTimer probe_timer{};

    bool stopped(const TracePathLeases *leases = nullptr) const
    {
        return (leases && !leases->available) || !net_budget->states_left || InputRepairBudget::stopped() ||
               probe_timer.expired(net_budget) || (cancel && *cancel && (*cancel)());
    }
    // Sample the deadline between expansions while checking leases and cancellation on every probe.
    // Called by blockedStart(), next(), visitJumps() and fastSearchToTakeoffAnchor().

    // Match the exact traced DST, including its Tile and node namespace.
    // Called by ForwardJoinSearch::next(), ForwardJoinSearch::blockedStart() and ForwardJoinSearch::visitJumps().
    bool isAnchor(const fpga::Tile &tile, fpga::CBNodeNameType type, int node) const
    {
        return &tile == &anchor && type == fpga::CB_NODE_DST && node == anchor_dst;
    }

    bool acceptPath(size_t before, const TracePathLeases *leases)
    {
        auto path = std::span(prefix).subspan(before);
        if (!accept_prefix || accept_prefix(path))
        {
            if (!finish_prefix)
                return true;
            const auto finish = [&]
            {
                const RouteSearchBudget::Pause pause{net_budget};
                return !RouteSearchBudget::expired(net_budget) && finish_prefix(path);
            };
            // Finish the joined prefix against live occupancy before returning to Forward.
            // Called by TracePathLeases after releasing the route's temporary bits.
            if (leases->withLiveLeases(finish))
                return true;
        }
        prefix.resize(before);
        return false;
    }
    // Keep a completed Takeoff prefix only when its caller accepts the route.
    // Called by next() when they reach the exact DST.

    bool land(fpga::Tile &tile, fpga::CBNodeNameType type, int node,
              const fpga::Tile &previous, size_t hops, const Path &path,
              bool occupied_takeoff_anchor = false, const TracePathLeases *leases = nullptr)
    {
        if (jumpOvershootsTarget(driver.coord, tile.coord, anchor.coord, overshoot_tiles))
            return false;
        auto *entered = &tile == &previous ||
            (shared_anchor && isAnchor(tile, type, node)) ? nullptr : &tile;
        std::optional<RouteTileVisit> entrance(std::in_place, entered);
        if (!entrance->accepted)
            return false;
        if (hops > max_hops)
        {
            depth_cutoff = true;
            return false;
        }
        const auto leave = [&] { entrance.reset(); };
        const auto reenter = [&] { entrance.emplace(entered); return entrance->accepted; };
        const TracePathLeases visit{leases, leave, reenter};
        return next(tile, type, node, hops, &path, occupied_takeoff_anchor, leases ? &visit : nullptr);
    }
    // Record eligible arrivals beyond this depth for the next STEP pass.
    // Called by ForwardJoinSearch::next(), blockedStart() and visitJumps().

    bool visitJumps(const LocalSearchNode &source, size_t hops, const Path *path, bool marked,
                    const TracePathLeases *leases)
    {
        return visitForwardJumpTargets(fpga::Device::current(), *source.tile, source.node,
            [&](const fpga::TileJumpTarget &target)
            {
                if (!target.tile || target.dst_node < 0 ||
                    jumpOvershootsTarget(source.tile->coord, target.tile->coord, anchor.coord, overshoot_tiles) ||
                    (marked && !isAnchor(*target.tile, fpga::CB_NODE_DST, target.dst_node)))
                    return false;
                auto edge = typedEndpointEdge(source, {target.tile, fpga::CB_NODE_DST, target.dst_node});
                edge.route_jump = target.jump_node;
                edge.dst_wire_name = target.dst_wire;
                const Path jump{std::move(edge), path};
                return land(*target.tile, fpga::CB_NODE_DST, target.dst_node, *source.tile,
                            hops + 1, jump, false, leases);
            }, [&] { return stopped(leases); });
    }
    // Continue toward the exact anchor while the departure remains leased.
    // Called by ForwardJoinSearch::next().

    bool next(fpga::Tile &tile, fpga::CBNodeNameType type, int node,
              size_t hops, const Path *path,
              bool occupied_takeoff_anchor = false, const TracePathLeases *leases = nullptr)
    {
        // fastSearchToTakeoffAnchor starts the timer before the first depth pass.
        if (stopped(leases) || !tile.cb_type || node < 0 || node >= CB_MAX_NODES)
            return false;
        if (isAnchor(tile, type, node))
        {
            const size_t before = prefix.size();
            path->appendInOrder(prefix);
            return acceptPath(before, leases);
        }

        auto &occupied = RouteEndpoints::terminalMask(tile, type);
        if ((type == fpga::CB_NODE_LOCAL && tile.isPinNodeLeased(node)) ||
            (path && ((occupied.testBit(node) && !occupied_takeoff_anchor) ||
                     (type == fpga::CB_NODE_LOCAL &&
                      inputLocalReserved(tile, node)) ||
                     (type == fpga::CB_NODE_JOINT &&
                      fpga::packedInputJointReservations(tile).testBit(node)))))
            return false;
        if (!InputRepairBudget::expand())
            return false;

        --net_budget->states_left;
        countRouteSearchExpansion(RouteSearchEngine::forward_join);
        EndpointNodeLease lease{occupied, node};
        const auto release = [&] { lease.release(); };
        const auto reacquire = [&]
        {
            if (!lease.available())
                return false;
            lease.restore();
            return true;
        };
        const TracePathLeases current_node{leases, release, reacquire};
        if (leases)
            leases = &current_node;
        const LocalSearchNode from{&tile, type, node};
        const auto edge_to = [&](fpga::Tile &target, fpga::CBNodeNameType to, int id)
        {
            auto edge = typedEndpointEdge(from, {&target, to, id});
            if (!path)
            {
                edge.local = node;
                edge.pos = ROUTE_POS_SOURCE;
            }

            return edge;
        };

        if (type == fpga::CB_NODE_SRC)
        {
            const bool marked = tile.cb.src_deadend.nodes.testBit(node);
            if (visitJumps(from, hops, path, marked, leases))
                return true;
            if (marked)
                return false;
        }

        const auto follow = [&](fpga::CBNodeNameType to, int id)
        {
            const Path edge{edge_to(tile, to, id), path};
            const size_t next_depth = hops + (to == fpga::CB_NODE_LOCAL || to == fpga::CB_NODE_JOINT);
            return LocalSearchDepth{max_hops, &depth_cutoff}.allows(next_depth) &&
                   next(tile, to, id, next_depth, &edge, false, leases);
        };
        if (visitForwardJoinNodes(from, anchor.coord - tile.coord, follow, [&] { return stopped(leases); }))
            return true;

        return type == fpga::CB_NODE_LOCAL && !stopped(leases) &&
               fpga::Device::current().visitLocalTargets(tile, node, [&](const fpga::TileLocalTarget &target)
               {
                   if (!target.tile || stopped(leases))
                       return false;
                   const Path edge{edge_to(*target.tile, target.node_type, target.node), path};
                   return land(*target.tile, target.node_type, target.node, tile,
                               hops + (target.node_type == fpga::CB_NODE_LOCAL || target.node_type == fpga::CB_NODE_JOINT),
                               edge, false, leases);
               });
    }
    // Follow typed arcs and physical JUMPs to the exact anchor after the occupied entry.
    // Called by ForwardJoinSearch::land() and recursively along typed Crossbar arcs.

    bool blockedStart(int local, const FixedTakeoffPreemptionProbe &eligible, const TracePathLeases *leases)
    {
        if (driver.isPinNodeLeased(local))
            return false;
        const NodeMask reserved = fpga::packedInputJointReservations(driver);
        return pnr::visitTakeoffJumps(driver, fpga::CB_NODE_LOCAL, local, anchor.coord,
            [&] { return stopped(leases); }, [&](const fpga::Wire &takeoff, fpga::Tile &target)
        {
            const size_t takeoff_depth = 1 + (takeoff.joint >= 0) + (takeoff.joint2 >= 0);
            if (!LocalSearchDepth{max_hops, &depth_cutoff}.allows(takeoff_depth))
                return TakeoffDecision::skip;
            const int src = takeoff.jump;
            const bool traced_anchor = isAnchor(target, fpga::CB_NODE_DST, takeoff.dst);
            const bool busy_anchor = !traced_anchor && target.cb.dst_busy.nodes.testBit(takeoff.dst);
            auto &sources = driver.cb.src_busy.nodes;
            auto &busy_joints = driver.cb.joint_busy.nodes;
            if ((!traced_anchor && driver.cb.src_deadend.nodes.testBit(src)) ||
                !(busy_anchor || sources.testBit(src) || busy_joints.testBit(takeoff.joint) ||
                  busy_joints.testBit(takeoff.joint2)) ||
                (!traced_anchor && !may_reach_anchor(target, takeoff.dst)) ||
                !InputRepairBudget::expand())
                return TakeoffDecision::skip;
            --net_budget->states_left;
            countRouteSearchExpansion(RouteSearchEngine::forward_join);
            if (!eligible(takeoff, traced_anchor))
                return TakeoffDecision::skip;
            if (traced_anchor)
            {
                const size_t before = prefix.size();
                prefix.push_back(takeoff);
                return acceptPath(before, leases) ? TakeoffDecision::accept : TakeoffDecision::reject;
            }
            std::array first_hop{
                EndpointNodeLease{driver.cb.local_busy.nodes, local},
                EndpointNodeLease{sources, src},
                EndpointNodeLease{busy_joints, takeoff.joint2},
                EndpointNodeLease{busy_joints, takeoff.joint}};
            const auto release = [&]
            {
                for (auto &bit : first_hop)
                    bit.release();
            };
            // Suspend the occupied Takeoff's temporary bits and preserve its incumbent owners.
            // Called by TracePathLeases before attempting to commit the joined route.
            const auto reacquire = [&]
            {
                if (!std::ranges::all_of(first_hop, &EndpointNodeLease::available))
                    return false;
                for (auto &bit : first_hop)
                    bit.restore();
                return true;
            };
            // Recover the first hop only if every bit still has its prior occupancy.
            // Called by TracePathLeases after rejection. Each bit may belong to a different mask.
            const TracePathLeases hop{leases, release, reacquire};
            const Path first{takeoff, nullptr};
            return land(target, fpga::CB_NODE_DST, takeoff.dst, driver, takeoff_depth, first,
                        busy_anchor, leases ? &hop : nullptr) ? TakeoffDecision::accept : TakeoffDecision::skip;
        }, reserved, overshoot_tiles);
    }
    // Check a proposed occupied Takeoff and join the remaining path to the traced anchor.
    // Called by fastSearchToTakeoffAnchor() for each output LOCAL.

};

} // namespace

// Borrow incoming JUMPs in their indexed physical order.
// Called by TraceRouteBackward::incomingJumps(), canPlaceAtReverseAnchor() and recordBackwardDstBlock().
std::span<const BackwardResolveSource> indexedBackwardSources(
    const BackwardResolveIndex &index, const BackwardResolveKey &key)
{
    const auto &incoming = index.sources;
    const auto found = incoming.find(key);
    return found == incoming.end() ? std::span<const BackwardResolveSource>{}
                                   : std::span<const BackwardResolveSource>(found->second);
}

// Preserve the compact wire representation for paths through zero to two JOINTs.
// Called by RouteDesign::sinkMoving() and RouteDesign::routeOutTry().
std::optional<LocalPath> RouteEndpoints::compactEndpointPath(const LocalNodePath &path)
{
    using namespace fpga;
    if (path.size == 2)
        return LocalPath{};
    if (path.size > 4 || path.size < 3 || path.parent->node.type != CB_NODE_JOINT)
        return std::nullopt;
    const int adjacent = path.parent->node.node;
    if (path.size == 3)
        return LocalPath{adjacent};
    if (path.parent->parent->node.type != CB_NODE_JOINT)
        return std::nullopt;
    const int other = path.parent->parent->node.node;
    return path.node.type == CB_NODE_DST ? LocalPath{other, adjacent} : LocalPath{adjacent, other};
}

// Emit the exact internal arcs in physical route order.
// Called by traceMovingConnection(), RouteDesign::sinkMoving(), RouteDesign::routeOutTry() and appendLocalEndpointEdges().
void RouteEndpoints::appendLocalEndpointEdges(const LocalNodePath &path,
                                        LocalSearchDirection direction,
                                        std::vector<fpga::Wire> &edges)
{
    if (!path.parent)
        return;
    if (direction == LocalSearchDirection::output)
    {
        appendLocalEndpointEdges(*path.parent, direction, edges);
        edges.push_back(typedEndpointEdge(path.parent->node, path.node));
    }

    else
    {
        edges.push_back(typedEndpointEdge(path.node, path.parent->node));
        appendLocalEndpointEdges(*path.parent, direction, edges);
    }

}

// A reverse anchor can host the driver if any linked Tile admits placement.
// Called by TraceRouteBackward::traceBackwardPath().
bool RouteEndpoints::canPlaceAtReverseAnchor(fpga::Tile &tile, int dst,
                                       const BackwardResolveIndex &index) const
{
    const auto incoming = resolveBackwardSources(index, {tile.coord.x, tile.coord.y, dst}, true);
    return std::ranges::any_of(*incoming, [&](const auto &source)
    {
        return source.tile && canPlaceIn(*source.tile);
    });
}

// Record an occupied source only after Moving admitted its placement Tile.
// Called by TraceRouteBackward::traceBackwardPath().
void RouteEndpoints::recordBackwardSourceBlock(BackwardTakeoffRoute &result,
                                        fpga::Tile &tile, int src) const
{
    retainBackwardBlocked(result, {{tile.coord, fpga::CB_NODE_SRC, src}});
}

// Report the first blocked reverse DST with an upstream Tile that can host the driver.
// Called by TraceRouteBackward::traceBackwardPath().
// Each incoming SRC can lead to a distinct candidate placement Tile.
void RouteEndpoints::recordBackwardDstBlock(BackwardTakeoffRoute &result,
                                     fpga::Tile &tile, int dst,
                                     BackwardResolveIndex &index) const
{
    if (!result.blocked_reverse_cut.empty())
        return;
    const auto incoming = resolveBackwardSources(index, {tile.coord.x, tile.coord.y, dst}, true);
    const auto sources = *incoming;
    const auto source = std::ranges::find_if(sources, [&](const auto &candidate)
    {
        return candidate.tile && canPlaceIn(*candidate.tile);
    });
    if (source == sources.end())
        return;

    std::vector<fpga::RouteCutNode> cuts{{tile.coord, fpga::CB_NODE_DST, dst}};
    if (driverState(*source->tile).src_busy.nodes.testBit(source->src))
        cuts.insert(cuts.begin(),
                    {source->tile->coord, fpga::CB_NODE_SRC, source->src});
    retainBackwardBlocked(result, cuts);
}

// Prepare immutable connectivity views before entering recursive tracing.
// Called by TraceRouteBackward::isDeadend(), TraceRouteBackward::run().
// Each indexed arrival has its own source Tile and node to register.
void RouteEndpoints::prepareBackwardTrace(BackwardResolveIndex &index)
{
    if (index.device)
        return;
    auto &trace = index.trace;
    if (trace.prepared)
        return;
    const auto &incoming = index.sources;
    trace.dst_directions.clear();
    for (const auto &[key, sources] : incoming)
    {
        const auto *target = fpga::Device::current().getTile(key.x, key.y);
        for (const auto &source : sources)
        {
            if (target && source.tile)
                trace
                    .dst_directions[target][fpga::CBType::hopDirectionIndex(
                        source.tile->coord - target->coord)]
                    .nodes.setBit(key.dst);
            if (source.tile && source.tile->cb_type &&
                !trace.crossbars.contains(source.tile->cb_type))
                trace.crossbars.emplace(
                    source.tile->cb_type,
                    CrossbarTraversal::backwardMasks(*source.tile->cb_type));
        }

    }

    trace.prepared = true;
}

bool RouteEndpoints::canPlaceIn(fpga::Tile &tile, RouteSearchBudget *parent_budget) const
{
    if (!placement_allowed)
        return true;
    const RouteSearchBudget::Pause pause{parent_budget};
    return placement_allowed(tile);
}
// Check packing eligibility outside the calling search timer when a budget is supplied.
// Called by sinkMoving(), next(), tryBlockedTakeoff(), canPlaceAtReverseAnchor(),
// canProbeSink(), tryDriver(), recordBackwardDstBlock(), and canGroundMarkedAnchor().

// Moving separates three decisions that must not be collapsed into
// a single placement eligibility check:
//
//   1. Can the trace use the routing resources of this Tile?
//   2. May the sink callback inspect this arrival?
//   3. Can the moving cell actually be placed here?
//
// A Tile may provide a valid transit path even when it has no
// suitable placement for the moving cell. Rejecting the Tile from
// the routing search merely because canPlaceIn() returns false
// would discard paths that could reach a suitable Tile farther on.
//
// Normally an ineligible arrival does not need a sink callback.
// Some Moving passes, however, explicitly request inspection of
// such arrivals. In that mode the callback may examine the arrival
// without the preliminary placement predicate accepting the Tile.
// The callback remains responsible for rejecting an unsuitable
// endpoint; permission to inspect is not permission to place.
//
// Keep inspect_ineligible_arrivals independent of placement_allowed.
// In particular, the preferred-site pass can suppress ineligible
// inspections without changing the ordinary Moving search policy.
//
// This predicate controls sink inspection only. It does not grant
// access to occupied routing resources, override deadend handling,
// or authorize an endpoint placement.
bool RouteEndpoints::canProbeSink(fpga::Tile &tile, RouteSearchBudget *parent_budget) const
{
    return sink && (inspect_ineligible_arrivals ||
        canPlaceIn(tile, sink_probe_mode == SinkProbeMode::simple ? nullptr : parent_budget));
}
// Decide whether a sink probe may inspect this arrival Tile outside the root's routing timer.
// Called by RouteEndpoints::appendTerminal() and TraceRouteForward::traceForwardPath().

// Check whether the forward trace has a mapped terminal or a physical exit.
// Called by TraceRouteForward::traceForwardPath().
bool RouteEndpoints::canContinueIn(const fpga::Tile &tile) const
{
    return terminal_tiles.empty() || !tile.cb_type ||
           !tile.cb_type->dst_by_src.values.empty() ||
           !tile.cb_type->local_by_local.values.empty() ||
           std::find(terminal_tiles.begin(), terminal_tiles.end(), &tile) !=
               terminal_tiles.end();
}

// A reserved input LOCAL may be visited only when this docking attempt can accept it as its own terminal.
// Called by RouteEndpoints::canEnterReservedLocal(), TraceRouteForward::traceForwardPath() and TraceRouteForward::tryLocalTerminal().
bool RouteEndpoints::hasLocalTerminal() const
{
    return static_cast<bool>(local_terminal);
}

// Allow a reserved input LOCAL only when RouteEndpoints has a local terminal to test.
// No in-tree callers.
bool RouteEndpoints::canEnterReservedLocal(fpga::Tile &tile, int node) const
{
    return !inputLocalReserved(tile, node) || hasLocalTerminal();
}

// Protect an input LOCAL from use as an intermediate transit node.
// Called by TraceRouteForward::traceForwardPath().
bool RouteEndpoints::blocksReservedTransit(fpga::Tile &tile, int node, bool root) const
{
    return !root && inputLocalReserved(tile, node);
}

// Keep terminal enumeration and its result buffer inside RouteEndpoints.
// Called by TraceRouteForward::traceForwardPath() and TraceRouteForward::tryLocalTerminal().
// The terminal wires must be appended individually in their existing order.
//
// A marked arrival may finish here but cannot leave this routing CB again.
bool RouteEndpoints::appendTerminal(fpga::Tile &tile, fpga::CBNodeNameType type,
                             int node, bool root_dst, bool terminal_only,
                             std::vector<fpga::Wire> &path,
                             RouteSearchBudget *parent_budget, LocalSearchDepth depth) const
{
    using namespace fpga;
    std::vector<fpga::Wire> terminal;
    const auto saved = sink_depth ? std::exchange(*sink_depth, depth) : LocalSearchDepth{};
    const on_return restore([&] { if (sink_depth) *sink_depth = saved; });
    // Restore the enclosing placement depth after the callback finishes its own recursive work.
    // Called by appendTerminal() on every return.
    if (type == CB_NODE_DST)
    {
        if (!canProbeSink(tile, parent_budget))
            return false;
        const RouteSearchBudget::Pause pause{sink_probe_mode == SinkProbeMode::simple ? nullptr : parent_budget};
        if (!sink(tile, node, root_dst, terminal))
            return false;
    }
    else if (type != CB_NODE_LOCAL || !local_terminal ||
             tile.cb.local_busy.nodes.testBit(node) || tile.isPinNodeLeased(node) ||
             !local_terminal(tile, node, terminal))
        return false;
    if (!depth.allows(route_detail::routeSearchDepth(terminal)))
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

    const size_t first = path.size();
    path.insert(path.end(), terminal.begin(), terminal.end());
    if (!terminal.empty() && terminal.front().type == fpga::Wire::WIRE_ROUTE_EDGE)
    {
        auto &entry = path[first];
        if (first)
        {
            auto &previous = path[first - 1];
            if (previous.type == fpga::Wire::WIRE_CROSSBAR && previous.jump >= 0 &&
                entry.from_node_type == fpga::CB_NODE_DST && entry.from_node == previous.dst &&
                entry.from == previous.to)
                previous.owns_anchor = true;
        }
        else if (type == fpga::CB_NODE_DST && !root_dst &&
                 entry.from_node_type == fpga::CB_NODE_DST && entry.from_node == node &&
                 entry.from == tile.coord)
        {
            // The retained jump's anchor was opened by a cut. This first
            // typed arc supplies its lease when the repaired route is claimed.
            entry.owns_from = true;
        }
    }
    return true;
}
// Append a proved terminal after checking eligibility and assign ownership of its arrival.
// Called by TraceRouteForward::traceForwardPath() and TraceRouteForward::tryLocalTerminal().
// The terminal-only check needs each fragment's coordinates and resource type.

// Preserve a blocked anchor for the caller's later targeted cut attempt.
// Called by TraceRouteForward::traceForwardPath().
void RouteEndpoints::recordBlockedArrival(fpga::Tile &tile, int dst) const
{
    if (blocked_arrival)
        blocked_arrival(tile, dst);
}

// Check a candidate source placement while its speculative path is leased.
// Called by RouteEndpoints::tryDriver() and TraceRouteBackward::run().
bool RouteEndpoints::hasDriver() const
{
    return driver_probe && static_cast<bool>(*driver_probe);
}

// Invoke the driver placement callback after the caller checks Tile eligibility.
// Called by TraceRouteBackward::traceBackwardPath().
bool RouteEndpoints::tryDriver(fpga::Tile &tile, int src,
                        BackwardTakeoffChoice &choice) const
{
    return hasDriver() && (*driver_probe)(tile, src, choice);
}

// Check the attempt time limit and caller cancellation during forward or backward routing.
// Called by RouteEndpoints::TerminalSearch::enter(), TraceRouteBackward::traceBackwardPath(), TraceRouteBackward::tryBlockedTakeoff() and TraceRouteForward::traceForwardPath().
bool RouteEndpoints::searchStopped() const
{
    return search_cancel && *search_cancel && (*search_cancel)();
}

// Look up the saved Crossbar state for this driver placement probe.
// Called by RouteEndpoints::driverState().
const fpga::CBState *RouteEndpoints::driverStateOverride(fpga::Tile &tile) const
{
    if (!driver_state)
        return nullptr;
    const auto found = driver_state->find(&tile);
    return found == driver_state->end() ? nullptr : &found->second;
}

// Read the driver's saved Crossbar state when present, otherwise the live Tile state.
// Called by RouteEndpoints::TerminalSearch::consider(), RouteEndpoints::recordBackwardDstBlock() and RouteEndpoints::visitBackwardTerminals().
const fpga::CBState &RouteEndpoints::driverState(fpga::Tile &tile) const
{
    if (const auto *state = driverStateOverride(tile))
        return *state;
    return tile.cb;
}

// Count physical entrances to each Crossbar on the active path and reject the fourth.
// Called by reverseFastSearchToAnchor(), materializeBlockedTakeoff() and routeBackwardToTakeoff(), with calls in docking_test.cpp.
// Visit counts depend on where one ordered fragment crosses into the next Tile.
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

// Join the already-proven free forward and backward paths through one exact bridge after its transit owners have been removed.
// Called by traceFixedConnection(), with calls in 3.3_endpoint_preemption_proof.cpp and docking_test.cpp.
bool materializeBlockedTakeoff(const BlockedTakeoff &bridge,
                              ReverseJoinResult &result)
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
        edge.to.x != bridge.anchor_tile.x ||
        edge.to.y != bridge.anchor_tile.y || edge.dst != bridge.anchor_dst)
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
// Called by buildBackwardResolveIndex().
//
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
    const std::function<bool(const fpga::Coord &)> &include_source)
{
    BackwardResolveIndex result;
    result.center = center;
    result.radius = radius;
    for (int y = center.y - radius; y <= center.y + radius; ++y)
    {
        for (int x = center.x - radius; x <= center.x + radius; ++x)
        {
            const fpga::Coord at{x, y};
            if (!withinSearchWindow(at, center, radius) || (include_source && !include_source(at)))
                continue;
            auto *source = device.getTile(x, y);
            if (!source || !source->cb_type)
                continue;
            for (const auto &[local, entries] : source->cb_type->local_by_local.values)
                if (!entries.empty())
                    device.visitLocalTargets(*source, local, [&](const fpga::TileLocalTarget &target)
                    {
                        const auto c = target.tile->coord;
                        result.local_incoming[{c.x, c.y, target.node_type, target.node}].push_back({source, local});
                        return false;
                    });
            if (device.routeTile(*source) != source)
                continue;
            for (const auto &[src, entries] : source->cb_type->dst_by_src.values)
            {
                ++result.mapping_scan_count;
                if (entries.empty()) continue;
                visitForwardJumpTargets(device, *source, src, [&](const fpga::TileJumpTarget &target)
                {
                    const auto c = target.tile->coord;
                    if (!withinSearchWindow(c, center, radius)) return false;
                    auto &arrivals = result.sources[{c.x, c.y, target.dst_node}];
                    if (std::ranges::any_of(arrivals, [&](const auto &edge)
                        { return edge.tile == source && edge.src == src; }))
                        return false;
                    insertBackwardSource(arrivals, {source, int(src), target.jump_node}, c);
                    ++result.mapping_reaches_count;
                    return false;
                }, [] { return false; });
                // Index each in-bounds physical source once per destination.
                // Called by visitForwardJumpTargets() for explicit fixture topology.
            }
        }
    }
    result.trace.complete_local_topology = !include_source && withinSearchWindow({0, 0}, center, radius) &&
        withinSearchWindow({device.size_width - 1, device.size_height - 1}, center, radius);
    return result;
}
// Index an explicit numeric fixture's bounded fabric and its typed LOCAL transitions.
// Called by standalone numeric routing fixtures and helpers without loaded fabric data.

// Decode incoming JUMPs for the exact arrival and filter only the current lookup.
// Called by Landing, Takeoff, Moving, preemption and backward-route diagnostics.
BackwardSources resolveBackwardSources(const BackwardResolveIndex &index,
                                       const BackwardResolveKey &key,
                                       bool include_external_sources)
{
    BackwardSources result;
    const auto in_bounds = [&](const fpga::Tile &source)
    {
        return (include_external_sources && index.allow_external_sources) ||
            withinSearchWindow(source.coord, index.center, index.radius);
    };
    // Apply the search's own window at the source of each JUMP.
    // Called for both loaded and explicitly indexed topology.

    if (index.device)
    {
        const auto *arrival = index.device->getTile(key.x, key.y);
        if (!arrival || !arrival->cb_type)
            return result;
        for (const auto &jump : arrival->cb_type->src_by_dst.get(key.dst))
        {
            const auto at = arrival->coord + jump.delta;
            auto *source = index.device->getTile(at.x, at.y);
            if (source && in_bounds(*source))
                result.decoded.push_back({source, jump.node, jump.node});
        }
        return result;
    }

    const auto indexed = indexedBackwardSources(index, key);
    if (include_external_sources || !index.filter_indexed_sources)
        result.indexed = indexed;
    else
        for (const auto &source : indexed)
            if (source.tile && in_bounds(*source.tile))
                result.decoded.push_back(source);
    return result;
}

ReverseJoinResult fastSearchToLandingAnchor(fpga::Tile &anchor_tile, int anchor_node,
                            const std::string &anchor_wire, fpga::Tile &target_tile,
                            NodeMask pin_nodes, int max_depth, int radius,
                            bool trace_backward_attempts, NodeMask reserved_terminal_joints,
                            BackwardResolveIndex *backward_index, bool source_local,
                            bool allow_takeoff_preemption, size_t *expansions_left,
                            bool compact_pass, const fpga::Coord *forward_origin,
                            LandingDepartureCheck *departure_check)
{
    if (max_depth < 0)
        max_depth = 10 * fastSearchStep(anchor_tile.coord, target_tile.coord);
    BackwardResolveIndex standalone_index;
    if (!backward_index)
    {
        auto &device = fpga::Device::current();
        const fpga::Coord center{device.size_width / 2, device.size_height / 2};
        const int whole_grid = std::max(device.size_width, device.size_height);
        if (device.reverse_topology_ready)
        {
            standalone_index.device = &device;
            standalone_index.center = center;
            standalone_index.radius = whole_grid;
        }
        else
            standalone_index = buildBackwardResolveIndex(device, center, whole_grid);
        backward_index = &standalone_index;
    }

    RouteEndpoints::prepareBackwardTrace(*backward_index);
    const size_t limit = expansions_left ? *expansions_left : RouteSearchBudget::default_state_limit;
    RouteSearchBudget budget{"fastSearchLanding", limit};
    RouteSearchBudget::enterSearch(&budget);
    const ReverseJoinOptions options{max_depth, radius, trace_backward_attempts,
        reserved_terminal_joints, backward_index, source_local, allow_takeoff_preemption,
        &budget, compact_pass, forward_origin, departure_check};
    auto result = reverseFastSearchToAnchor(
        anchor_tile, anchor_node, anchor_wire, target_tile, pin_nodes, options);
    result.backward_pop_count = static_cast<int>(limit - budget.states_left);
    if (expansions_left)
        *expansions_left = budget.states_left;
    if (departure_check)
        departure_check->interrupted |= options.stopped();
    if (RouteSearchBudget::expired(&budget))
    {
        result.success = false;
        result.fragments.clear();
        result.blocked_bridges.clear();
        result.blocked_terminal_reachable = false;
        result.blocked_terminal_fragments.clear();
    }
    return result;
}
// Ground the reached forward node through a reverse search from the mapped input LOCAL.
// Called by RouteDesign::routeDesign(), traceFixedConnection(), traceMovingConnection() and the Landing regression fixtures.

bool searchFreeTakeoffAnchor(fpga::Tile &driver_tile, const NodeMask &output_locals,
    fpga::Tile &anchor_tile, int anchor_dst, std::vector<fpga::Wire> &prefix,
    size_t &expansions_left, const BackwardTakeoffCancel *cancel,
    const TakeoffPathAccept &accept_prefix, BackwardResolveIndex *incoming, RouteOvershoot overshoot,
    size_t max_hops, const TakeoffPathAccept &finish_prefix, bool *hop_cutoff,
    bool component_checked)
{
    if (!driver_tile.cb_type || !anchor_tile.cb_type || anchor_dst < 0 || anchor_dst >= CB_MAX_NODES)
        return false;

    RouteEndpoints endpoint;
    endpoint.search_cancel = cancel;
    if (finish_prefix)
        endpoint.commit_reached_sink = [&](std::span<const fpga::Wire> path, size_t)
        {
            return finish_prefix(path);
        };
    fpga::Tile *target[] = {&anchor_tile};
    endpoint.terminal_tiles = target;
    TraceRouteForward trace;
    trace.docking = &endpoint;
    trace.join_tile = &anchor_tile;
    trace.join_dst = anchor_dst;
    trace.join_incoming = incoming;
    trace.join_component_checked = component_checked;
    trace.overshoot = overshoot;
    trace.accept_join = accept_prefix ? &accept_prefix : nullptr;
    trace.engine = RouteSearchEngine::forward_join;
    trace.max_hops = max_hops;
    RouteDiagnostic diagnostic;
    if (RouteCongestionTrace::current)
    {
        diagnostic.decisions = &RouteCongestionTrace::current->stream();
        trace.diagnostic = &diagnostic;
    }
    bool joined = false;
    visitSearchNodes(*driver_tile.cb_type, fpga::CB_NODE_LOCAL, output_locals, [&](int local)
    {
        if (!expansions_left || driver_tile.isPinNodeLeased(local))
            return !expansions_left;
        trace.max_expansions = expansions_left;
        joined = trace.run(&driver_tile, fpga::CB_NODE_LOCAL, local, anchor_tile.coord,
                           0, false, 0, nullptr, nullptr, hop_cutoff);
        expansions_left -= std::min(expansions_left, trace.expansions_used);
        return joined;
    });
    if (joined)
        prefix.insert(prefix.end(), std::make_move_iterator(trace.fragments.begin()),
                      std::make_move_iterator(trace.fragments.end()));
    return joined;
}
// Trace the exact reverse DST from each free mapped output within the given number of JUMPs.
// Called by fastSearchToTakeoffAnchor(), fastSearchToDirectTakeoffAnchor() and MovedSourceTrunks::planReconnections().
// Each mapped output LOCAL can lead through different Crossbar resources and uses its own search states.

bool fastSearchToDirectTakeoffAnchor(fpga::Tile &driver_tile, const NodeMask &output_locals,
    fpga::Tile &anchor_tile, int anchor_dst, std::vector<fpga::Wire> &prefix,
    size_t &expansions_left, const BackwardTakeoffCancel *cancel,
    const TakeoffPathAccept &accept_prefix, BackwardResolveIndex &incoming, RouteOvershoot overshoot,
    const TakeoffPathAccept &finish_prefix)
{
    return searchFreeTakeoffAnchor(driver_tile, output_locals, anchor_tile, anchor_dst, prefix,
        expansions_left, cancel, accept_prefix, &incoming, overshoot, 1, finish_prefix, nullptr);
}
// Prove one free JUMP from the mapped output to a distant DST.
// Called by TraceRouteBackward::tryForwardJoin() when Backward has resolved the mapped driver's SRC.

bool searchBackwardComponent(BackwardResolveIndex &index, const LocalSearchNode &from,
                             LandingLinks links, VisitComponentNode enter, CheckComponentLink follow)
{
    auto &tile = *from.tile;
    if (!tile.cb_type || from.node < 0 || from.node >= CB_MAX_NODES)
        return false;
    const auto follow_links = [&](fpga::CBNodeNameType type, int node)
    {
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
                    done = searchBackwardComponent(index, {source, before, input}, child_links, enter, follow);
            });
        return done;
    };
    // A rejected child leaves the link status of its siblings unchanged.
    // Called by traverseLocalNodes() after traversing the Crossbar predecessors of a node.
    return traverseLocalNodes(*tile.cb_type, LocalSearchDirection::input, from.type, from.node,
        [&](fpga::CBNodeNameType kind, int id) { return enter(tile, kind, id, links); }, follow_links);
}
// Traverse a free component through the same blocking local and physical predecessor calls.
// Called by traceMovingConnectionImpl(), fastSearchCanReachStart(), fastSearchToTakeoffAnchor() and recursively.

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
    const auto enter = [&](Tile &tile, CBNodeNameType type, int node, LandingLinks)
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

// Join a fixed output to the exact traced DST through free arcs or one eligible occupied Takeoff.
// Called by TraceRouteBackward::tryForwardJoin(), backwards_resolve.cpp and checkDirectionPriority().
bool fastSearchToTakeoffAnchor(fpga::Tile &driver_tile, const NodeMask &output_locals,
                           fpga::Tile &anchor_tile, int anchor_dst,
                           std::vector<fpga::Wire> &prefix, size_t &expansions_left,
                           const BackwardTakeoffCancel *cancel,
                           const FixedTakeoffPreemptionProbe &occupied_takeoff,
                           const TakeoffPathAccept &accept_prefix,
                           BackwardResolveIndex *incoming, RouteOvershoot overshoot,
                           size_t max_hops, const TakeoffPathAccept &finish_prefix, bool *hop_cutoff)
{
    using namespace fpga;
    if (max_hops == 0)
        return false;
    const size_t hop_limit = std::min(max_hops, 10 * fastSearchStep(driver_tile.coord, anchor_tile.coord));
    if (hop_limit < max_hops)
        hop_cutoff = nullptr;
    if (!occupied_takeoff)
        return searchFreeTakeoffAnchor(driver_tile, output_locals, anchor_tile, anchor_dst, prefix,
            expansions_left, cancel, accept_prefix, incoming, overshoot, hop_limit, finish_prefix, hop_cutoff);

    if (!driver_tile.cb_type || !anchor_tile.cb_type ||
        anchor_dst < 0 || anchor_dst >= CB_MAX_NODES)
        return false;

    driver_tile.cb_type->ensureDerivedMasks();
    const bool shared_anchor = RouteTileVisit::visits(anchor_tile) != 0;
    auto *entered = shared_anchor && &driver_tile == &anchor_tile ? nullptr : &driver_tile;
    std::optional<RouteTileVisit> start(std::in_place, entered);
    if (!start->accepted)
        return false;
    const auto leave = [&] { start.reset(); };
    const auto reenter = [&] { start.emplace(entered); return start->accepted; };
    const TracePathLeases root{nullptr, leave, reenter};
    RouteSearchBudget budget{"fastSearchOccupiedTakeoff", expansions_left};
    RouteSearchBudget::enterSearch(&budget);
    absl::flat_hash_map<const fpga::Tile *, std::array<NodeMask, CB_NODE_DST + 1>> reachable;
    bool component_checked = false, component_closed = false;
    const auto may_reach_anchor = [&](fpga::Tile &first, int dst)
    {
        if (!component_checked)
        {
            component_checked = true;
            size_t measure_left = std::min(budget.states_left / 4, route_detail::full_search_states_per_hop / 4);
            if (incoming && measure_left &&
                incoming->completeTopology())
            {
                // Count an occupied first DST as a candidate but do not walk through its owner.
                // Called by searchBackwardComponent() for the occupied Takeoff proof.
                const auto enter = [&](Tile &tile, CBNodeNameType type, int node, LandingLinks)
                {
                    auto &visited = reachable[&tile][type];
                    if (visited.testBit(node))
                        return SearchStep::stop;
                    visited.setBit(node);
                    const bool terminal = &tile == &anchor_tile && type == CB_NODE_DST && node == anchor_dst;
                    if (!terminal && (RouteEndpoints::terminalMask(tile, type).testBit(node) ||
                                      (type == CB_NODE_LOCAL && tile.isPinNodeLeased(node))))
                        return SearchStep::stop;
                    if (!measure_left || !routeSearchHasStackRoom() || InputRepairBudget::stopped() ||
                        RouteSearchBudget::expired(&budget) || (cancel && *cancel && (*cancel)()) ||
                        !InputRepairBudget::expand())
                        return SearchStep::done;
                    --measure_left;
                    --budget.states_left;
                    countRouteSearchExpansion(RouteSearchEngine::forward_join);
                    return SearchStep::expand;
                };
                const auto follow = [&](const LocalSearchNode &from, Coord at, CBNodeNameType before, LandingLinks &)
                {
                    const auto to = from.tile->coord;
                    if (jumpOvershootsTarget(driver_tile.coord, at, anchor_tile.coord, overshoot.tiles) ||
                        (before == CB_NODE_SRC && jumpOvershootsTarget(at, to, anchor_tile.coord, overshoot.tiles)))
                        return SearchStep::stop;
                    return SearchStep::expand;
                };
                // Restrict incoming JUMPs to the fixed Takeoff corridor.
                // Called by searchBackwardComponent() before changing Tiles.
                component_closed = !searchBackwardComponent(*incoming, {&anchor_tile, CB_NODE_DST, anchor_dst},
                                                       LandingLinks::jumps, enter, follow);
            }
        }
        const auto component = reachable.find(&first);
        return !component_closed || (component != reachable.end() && component->second[CB_NODE_DST].testBit(dst));
    };
    // Skip first arrivals outside a closed component and leave an incomplete measurement eligible.
    // Called by ForwardJoinSearch::blockedStart() before previewing an occupied Takeoff.
    const size_t original_prefix_size = prefix.size();
    const auto stopped = [&]
    {
        return budget.states_left == 0 || InputRepairBudget::stopped() ||
               RouteSearchBudget::expired(&budget) || (cancel && *cancel && (*cancel)());
    };
    // Keep the occupied Takeoff under one allowance while it deepens.
    // Called by iterativeFastSearch() between its passes.
    const auto attempt = [&](size_t depth, bool &cutoff)
    {
        ForwardJoinSearch search{driver_tile, anchor_tile, anchor_dst, overshoot.tiles,
                                 cancel, prefix, accept_prefix, finish_prefix, shared_anchor,
                                 &budget, depth, cutoff, may_reach_anchor};
        bool joined = false;
        visitSearchNodes(*driver_tile.cb_type, fpga::CB_NODE_LOCAL, output_locals, [&](int local)
        {
            if (search.stopped())
                return true;
            joined = search.blockedStart(local, occupied_takeoff, finish_prefix ? &root : nullptr);
            return joined;
        });
        if (hop_cutoff && depth == hop_limit)
            *hop_cutoff |= cutoff;
        return joined;
    };
    // Check every mapped output at the current depth before opening the next pass.
    // Called by iterativeFastSearch() for occupied Takeoff joins.
    // Each output LOCAL can reach different first JUMPs that require their own replacement proof.
    const bool joined = iterativeFastSearch(driver_tile.coord, anchor_tile.coord, hop_limit,
                                            attempt, stopped);
    expansions_left = budget.states_left;
    if (RouteSearchBudget::expired(finish_prefix && joined ? nullptr : &budget))
    {
        prefix.resize(original_prefix_size);
        return false;
    }
    return joined;
}
// Step the Takeoff depth toward the exact reverse DST and prove the suffix before accepting an occupied JUMP.
// Called by TraceRouteBackward::tryForwardJoin(), with calls in backwards_resolve.cpp and angle_priority.cpp.
// Each mapped output has distinct physical exits that need independent lease checks.

BackwardTakeoffRoute routeBackwardToInput(
    fpga::Tile &target_tile, NodeMask pin_nodes, fpga::Coord source_hint,
    int radius, const BackwardTakeoffProbe &source_probe,
    BackwardResolveIndex *backward_index, const BackwardTakeoffCancel &cancel,
    BackwardTakeoffStateView *state_view,
    const RouteAnchorOffsets *anchors, int max_depth)
{
    return routeBackwardToTakeoff(target_tile, pin_nodes, source_hint,
                                  max_depth, radius, -1, source_probe,
                                  backward_index, cancel, 0, 0, 0, state_view,
                                  anchors, source_probe);
}

// Validate the input against its driver or retained route using the supplied occupancy.
// Called by endpoint_search.cpp, moving_test.cpp and source_candidate_inputs.cpp.

BackwardTakeoffRoute
routeBackwardToTakeoff(fpga::Tile &target_tile, NodeMask pin_nodes,
                           fpga::Coord source_hint, int max_depth, int radius,
                           int source_radius, const BackwardTakeoffProbe &probe,
                           BackwardResolveIndex *prebuilt_backward_index,
                           const BackwardTakeoffCancel &cancel,
                           size_t max_expansions, size_t probe_offset,
                           size_t max_probes,
                           BackwardTakeoffStateView *state_view,
                           const RouteAnchorOffsets *anchors,
                           const BackwardTakeoffProbe &preferred_probe,
                           const BackwardTakeoffPathProbe &path_probe,
                           const NodeMask &reserved_terminal_joints)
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

        // Emit the final backward-search counters when the search scope exits.
        // Called on scope exit in routeBackwardToTakeoff().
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
        for (const auto &[anchor, offset] : *anchors)
        {
            const auto &[tile, dst] = anchor;
            if (tile && dst >= 0 && dst < CB_MAX_NODES)
                retained_dsts[tile].setBit(dst);
        }

    const auto state = [&](fpga::Tile &tile) -> fpga::CBState &
    {
        if (state_view)
            if (auto found = state_view->find(&tile); found != state_view->end())
                return found->second;
        return tile.cb;
    };
    // Check and lease each node in the same projected or live Crossbar.
    // Called by the Takeoff, retained anchor, transit and Landing checks below.

    const size_t max_takeoff_probes = max_probes == 0
                                          ? std::numeric_limits<size_t>::max()
                                          : std::max<size_t>(2, max_probes);
    BackwardResolveIndex local_index;
    BackwardResolveIndex *index = prebuilt_backward_index;
    if (!index)
    {
        auto &device = fpga::Device::current();
        if (device.reverse_topology_ready)
        {
            local_index.device = &device;
            local_index.center = target_tile.coord;
            local_index.radius = radius;
            local_index.allow_external_sources = false;
        }
        else
            local_index = buildBackwardResolveIndex(device, target_tile.coord, radius);
        index = &local_index;
    }
    RouteEndpoints::prepareBackwardTrace(*index);

    size_t depth_limit = 0;
    bool depth_cutoff = false;
    auto accept_takeoff = [&](const BackwardResolveSource &source,
                              const ReverseTraceHop &node,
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

        const size_t takeoff_depth = takeoff.local_edges.empty()
            ? size_t(takeoff.joint >= 0) + size_t(takeoff.joint2 >= 0) : takeoff.local_edges.size() - 1;
        if (accepted && !LocalSearchDepth{depth_limit, &depth_cutoff}.allows(node.depth + 1 + takeoff_depth))
            return false;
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

    // Extend an existing partial route only through its exact numeric anchor.
    // The anchor remains owned by the prefix; the new suffix leases its SRC.
    auto accept_anchor =
        [&](const BackwardResolveSource &source, const ReverseTraceHop &node)
    {
        if (!anchors || !source.tile || !source.tile->cb_type)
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
            source.tile->cb_type->dsts_reaching_src.get(source.src).nodes;
        return visitDestinationsByAngle(*source.tile->cb_type, index->incomingDirections(*source.tile),
            source_hint - source.tile->coord, candidate_dsts, [&](int anchor_dst)
            {
                const auto found = anchors->find({source.tile, anchor_dst});
                if (found == anchors->end())
                    return false;

                ++result.anchor_candidates;
                const auto &crossbar = state(*source.tile);
                const auto path = findCompactTransitPath(*source.tile->cb_type, anchor_dst, source.src, crossbar.joint_busy.nodes);
                if (!path)
                    return false;
                const int joint = path->joint, joint2 = path->joint2;
                const bool shared_entry = crossbar.dst_busy.nodes.testBit(anchor_dst);

                if (!LocalSearchDepth{depth_limit, &depth_cutoff}.allows(
                        node.depth + 1 + (joint >= 0) + (joint2 >= 0)))
                    return false;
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
                if (shared_entry && suffixUsesDst(std::span{candidate}.subspan(1), source.tile->coord, anchor_dst))
                    return false;
                markGraphArrivals(candidate);
                if (!combinatorialRouteVisitsValid(candidate))
                {
                    ++result.tile_visit_reject_count;
                    return false;
                }

                result.fragments = std::move(candidate);
                result.source_tile = source.tile;
                result.source_src = source.src;
                result.anchor_id = found->second;
                result.completed_from_anchor = true;
                result.success = true;
                return true;
            }, [&] { return cancel && cancel(); });
    };

    const size_t state_limit = max_expansions ? max_expansions : RouteSearchBudget::default_state_limit;
    RouteSearchBudget budget{"fastSearchBackwardToTakeoff", state_limit};
    RouteSearchBudget::enterSearch(&budget);
    const auto stopped_by_caller = [&]
    {
        return RouteSearchBudget::expired(&budget) || (cancel && cancel());
    };
    size_t candidate_index = 0;
    const bool current_placement = preferred_probe && probe_offset == 0;
    // Keep the exact occupied boundaries for the caller's preemption policy.
    // These are reported edges, never open paths or queued continuations.
    bool has_blocked_path = false;

    const auto visit_sources = [&](const BackwardResolveSource &source,
                                   const ReverseTraceHop &node)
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

    const auto walk = [&](const auto &self, const ReverseTraceHop &node) -> bool
    {
        if (stopped_by_caller())
            return true;
        if (!budget.states_left || !InputRepairBudget::expand())
        {
            result.expansion_limit_reached = true;
            result.remaining_frontier = 1;
            return true;
        }

        --budget.states_left;
        countRouteSearchExpansion(RouteSearchEngine::backward_join);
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
            result.diagnostic_all_sources = 0;
            result.diagnostic_window_sources = 0;
            result.diagnostic_previous_dsts = 0;
            result.diagnostic_free_previous_dsts = 0;
            result.diagnostic_children = 0;
            result.diagnostic_uses_loaded_topology = index->device != nullptr;
            if (!has_blocked_path)
            {
                result.failure_tile = node.tile;
                result.failure_dst = node.dst;
            }

            result.diagnostic_all_sources = resolveBackwardSources(*index, key, true).size();
            result.diagnostic_window_sources = resolveBackwardSources(*index, key).size();

        }

        const auto finish_walk = [&](bool stopped)
        {
            if (deepest && node.depth == result.diagnostic_depth && !has_blocked_path)
                result.diagnostic_fragments = node.suffix();
            return stopped;
        };
        // Materialize the deepest diagnostic suffix while its recursive links are live.
        // Called when this backward RouteEndpoints frame finishes examining its predecessors.

        const auto incoming = resolveBackwardSources(*index, key);
        if (!incoming)
            return finish_walk(false);
        if (deepest)
            result.diagnostic_incoming_sources = incoming->size();
        if (static_cast<size_t>(node.depth) >= depth_limit)
        {
            depth_cutoff |= !incoming->empty();
            if (deepest)
                result.diagnostic_depth_limit_reached = true;
            return finish_walk(false);
        }

        const bool dst_deadend = node.tile->cb.dst_deadend.nodes.testBit(node.dst);
        if (dst_deadend)
            ++result.failure_cache_hits;

        // A takeoff or a retained anchor at this hop can finish the search.
        // Test those endpoints before descending through any predecessor DST.
        const auto usable_source = [&](const BackwardResolveSource &source)
        {
            if (!source.tile || !source.tile->cb_type ||
                state(*source.tile).src_busy.nodes.testBit(source.src))
                return false;
            if (!anchors_only && jumpOvershootsTarget(node.tile->coord, source.tile->coord,
                                                     source_hint))
                return false;
            if (source.tile == node.tile || RouteTileVisit::available(source.tile))
                return true;
            ++result.tile_visit_reject_count;
            return false;
        };

        const BackwardIncoming jumps{.indexed_sources = *incoming, .arrival = node.tile->coord};
        const auto angle = source_hint - node.tile->coord;
        const bool finished = visitIncomingJumpsByAngle(jumps, angle, [&](const auto &source, CrossbarTransit)
        {
            if (!usable_source(source))
                return false;
            ++result.incoming_edges;
            return stopped_by_caller() || visit_sources(source, node);
        }, stopped_by_caller);
        // Try terminal Takeoffs before entering another Crossbar.
        // Called by visitIncomingJumpsByAngle() for a fixed or retained source.
        if (finished || dst_deadend)
            return finish_walk(finished);

        return finish_walk(visitIncomingJumpsByAngle(jumps, angle, [&](const auto &source, CrossbarTransit)
        {
            if (!usable_source(source))
                return false;
            auto &tile = *source.tile;
            const RouteTileVisit entrance{node.tile == &tile ? nullptr : &tile};
            if (!entrance.accepted)
                return false;
            tile.cb_type->ensureDerivedMasks();
            const auto &dsts = tile.cb_type->dsts_reaching_src.get(source.src).nodes;
            if (visitDestinationsByAngle(*tile.cb_type, index->incomingDirections(tile), source_hint - tile.coord,
                                   dsts, [&](int dst)
            {
                if (deepest)
                    ++result.diagnostic_previous_dsts;
                auto &live = state(tile);
                const auto path = findCompactTransitPath(*tile.cb_type, dst, source.src, live.joint_busy.nodes);
                if (!path)
                    return false;
                const int joint = path->joint, joint2 = path->joint2;
                const auto name = dstName(tile, dst);
                const auto edge = reverseTraceEdge(source, node, dst, joint, joint2,
                                              ROUTE_POS_TRANSIT, name);
                const int next_depth = node.depth + 1 + (joint >= 0) + (joint2 >= 0);
                if (!LocalSearchDepth{depth_limit, &depth_cutoff}.allows(next_depth))
                    return false;
                const ReverseTraceHop previous{&tile, dst, name, &node, edge, {}, next_depth};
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
                const EndpointNodeLease departure{live.src_busy.nodes, source.src};
                const EndpointNodeLease arrival{live.dst_busy.nodes, dst};
                const EndpointNodeLease relay{live.joint_busy.nodes, joint};
                const EndpointNodeLease first_relay{live.joint_busy.nodes, joint2};
                return self(self, previous);
            }, stopped_by_caller))
                return true;

            // A relay LOCAL is part of this CB hop. Keep its typed edges in
            // this invocation while the previous anchor is traced.
            return visitTakeoffPathsViaLocal(tile, source.src, state(tile), *index, budget,
                               stopped_by_caller, [&](const LocalNodePath &path)
            {
                const int dst = path.node.node;
                std::vector<fpga::Wire> internal_edges;
                internal_edges.reserve(path.size - 1);
                // Emit each typed arc from the upstream DST toward the downstream SRC.
                // Called by the visitTakeoffPathsViaLocal() path visitor in routeBackwardToTakeoff().
                // Each adjacent pair contributes a distinct ordered wire to the result.
                for (auto *hop = &path; hop->parent; hop = hop->parent)
                    internal_edges.push_back(typedEndpointEdge(
                        {&tile, hop->node.type, hop->node.node},
                        {&tile, hop->parent->node.type, hop->parent->node.node}));

                const auto physical = typedEndpointEdge(
                    {&tile, fpga::CB_NODE_SRC, source.src},
                    {node.tile, fpga::CB_NODE_DST, node.dst});
                const ReverseTraceHop previous{&tile, dst, dstName(tile, dst),
                                          &node, physical, internal_edges,
                                          node.depth + static_cast<int>(path.size) - 1};
                return self(self, previous);
            }, {depth_limit - node.depth - 1, &depth_cutoff});
        }, stopped_by_caller));
        // Continue from each available incoming SRC with its visit held.
        // Called by the transit pass of visitIncomingJumpsByAngle().
    };

    const RouteTileVisit start{&target_tile};
    if (!start.accepted)
    {
        ++result.tile_visit_reject_count;
        return result;
    }

    result.probe_offset_used = probe_offset;
    const auto visit_pin = [&](int pin)
    {
        auto &terminal_state = state(target_tile);
        const bool compact_finished = visitLandingEntriesByAngle(target_tile, pin, source_hint,
            index->incomingDirections(target_tile), [&](int dst)
        {
            return target_tile.incoming_dst_nodes == NodeMask{} || target_tile.incoming_dst_nodes.testBit(dst);
        }, [&](const auto &entry)
        {
            const auto terminal = terminalWires(target_tile, pin, entry);
            if (result.diagnostic_fragments.empty())
                result.diagnostic_fragments.assign(terminal.begin(), terminal.end());
            if (target_tile.isPinNodeLeased(pin) ||
                reserved_terminal_joints.testBit(entry.joint) ||
                reserved_terminal_joints.testBit(entry.joint2) ||
                !canUseLocalInput(terminal_state, entry.dst, pin,
                                  {entry.joint, entry.joint2}))
                return false;
            const int landing_depth = (entry.joint >= 0) + (entry.joint2 >= 0);
            if (!LocalSearchDepth{depth_limit, &depth_cutoff}.allows(landing_depth))
                return false;
            const ReverseTraceHop root{&target_tile, entry.dst, terminal[0].dst_wire_name,
                                       nullptr, {}, terminal, landing_depth};
            const EndpointNodeLease input{terminal_state.local_busy.nodes, pin};
            const EndpointNodeLease arrival{terminal_state.dst_busy.nodes, entry.dst};
            const EndpointNodeLease relay{terminal_state.joint_busy.nodes, entry.joint};
            const EndpointNodeLease first_relay{terminal_state.joint_busy.nodes, entry.joint2};
            return walk(walk, root);
        }, stopped_by_caller);
        if (compact_finished || result.success || !anchors_only || state_view || stopped_by_caller() ||
            target_tile.isPinNodeLeased(pin) || target_tile.cb.local_busy.nodes.testBit(pin))
            return compact_finished;

        // Charge the typed ingress and the physical suffix to the same allowance.
        const ReverseJoinOptions landing{.radius = 0,
            .reserved_terminal_joints = reserved_terminal_joints,
            .net_budget = &budget};
        return visitTypedLandingEntries(target_tile, pin, landing,
            [&](const ReverseTraceHop &arrival)
            {
                if (arrival.tile->cb.dst_busy.nodes.testBit(arrival.dst))
                    return false;
                const EndpointNodeLease entry{arrival.tile->cb.dst_busy.nodes, arrival.dst};
                return walk(walk, arrival);
            }, 0, nullptr, {depth_limit, &depth_cutoff});
    };
    // Trace one sink LOCAL through its compact and typed Landing entries.
    // Called at each STEP by visitSearchNodes() in search_depth().
    const auto search_depth = [&](size_t limit, bool &cutoff)
    {
        depth_limit = limit;
        depth_cutoff = false;
        const bool finished = visitSearchNodes(*target_tile.cb_type, fpga::CB_NODE_LOCAL, pin_nodes, visit_pin);
        cutoff = depth_cutoff;
        return finished || result.success;
    };
    // Trace the available sink LOCALs at one depth under the shared backward allowance.
    // Called by iterativeFastSearch() for mapped Takeoffs and retained branch searches.
    auto destination = source_hint;
    if (anchors_only)
    {
        int nearest = std::numeric_limits<int>::max();
        for (const auto &[arrival, offset] : *anchors)
            if (arrival.first && routeSquareDistance(target_tile.coord, arrival.first->coord) < nearest)
            {
                destination = arrival.first->coord;
                nearest = routeSquareDistance(target_tile.coord, destination);
            }
    }
    const size_t max_hops = max_depth > 0 ? static_cast<size_t>(max_depth)
                                        : 10 * fastSearchStep(target_tile.coord, destination);
    iterativeFastSearch(target_tile.coord, destination, max_hops, search_depth, stopped_by_caller);
    result.expanded = state_limit - budget.states_left;
    if (!result.success && !budget.states_left)
    {
        result.expansion_limit_reached = true;
        result.remaining_frontier = 1;
    }
    if (RouteSearchBudget::expired(&budget))
    {
        result.success = false;
        result.fragments.clear();
    }
    return result;
}
// Step backward from the input to a mapped Takeoff or a retained arrival.
// Called by routeBackwardToInput(), routeBackwardToAnchors(), endpoint_search.cpp, fanout_gap_replay.cpp and moving_test.cpp.

// Search destination-to-source until a free suffix reaches an existing partial-route anchor; no placement or source-local probe is performed.
// Used in docking_test.cpp.
BackwardTakeoffRoute routeBackwardToAnchor(fpga::Tile &target_tile,
                                           NodeMask pin_nodes,
                                           fpga::Tile &anchor_tile, int dst,
                                           int max_depth, int radius,
                                           BackwardResolveIndex *backward_index,
                                           const BackwardTakeoffCancel &cancel,
                                           size_t max_expansions)
{
    RouteAnchorOffsets anchors{{{&anchor_tile, dst}, 0}};
    return routeBackwardToAnchors(target_tile, pin_nodes, anchors, max_depth,
                                  radius, backward_index, cancel,
                                  max_expansions);
}

// Trace backward through compact or typed Landing to a reachable retained prefix anchor.
// Called by traceMovingConnection(), RouteDesign::tryCompleteMovingSourcePrefix() and routeBackwardToAnchor(),
// with calls in docking_test.cpp and moving_test.cpp.
BackwardTakeoffRoute routeBackwardToAnchors(
    fpga::Tile &target_tile, NodeMask pin_nodes,
    const RouteAnchorOffsets &anchors, int max_depth, int radius,
    BackwardResolveIndex *backward_index, const BackwardTakeoffCancel &cancel,
    size_t max_expansions, const NodeMask &reserved_terminal_joints)
{
    return routeBackwardToTakeoff(
        target_tile, pin_nodes,
        target_tile.coord,
        max_depth, radius, -1, {}, backward_index, cancel, max_expansions, 0, 0,
        nullptr, &anchors, {}, {}, reserved_terminal_joints);
}

// Retain the first nonempty cut reported by backward RouteEndpoints.
// Called by RouteEndpoints::recordBackwardDstBlock() and RouteEndpoints::recordBackwardSourceBlock().
void RouteEndpoints::retainBackwardBlocked(BackwardTakeoffRoute &result,
                                    const std::vector<fpga::RouteCutNode> &cuts)
{
    if (cuts.empty() || !result.blocked_reverse_cut.empty())
        return;
    result.blocked_reverse_cut = cuts;
    ++result.blocked_reverse_edges;
}

// Append terminal nodes from the root through the selected entry.
// Called by RouteEndpoints::TerminalSearch::enter() and recursively by appendNodes().
void RouteEndpoints::TerminalSearch::appendNodes(
    const LocalNodePath &path, std::vector<LocalSearchNode> &nodes)
{
    if (path.parent)
        appendNodes(*path.parent, nodes);
    nodes.push_back(path.node);
}

// Emit each directed edge from the selected entry to the mapped input pin.
// Called by RouteEndpoints::TerminalSearch::enter() and retainTypedDiagnostic().
// Each edge connects a distinct pair of consecutive nodes on the selected path.
void RouteEndpoints::TerminalSearch::appendSuffix(
    const LocalNodePath &path, fpga::Tile &target, int pin,
    std::vector<fpga::Wire> &suffix)
{
    for (auto *step = &path; step->parent; step = step->parent)
        suffix.push_back(typedEndpointEdge(step->node, step->parent->node));

    fpga::Wire endpoint;
    endpoint.type = fpga::Wire::WIRE_TILE_PIN;
    endpoint.from = endpoint.to = target.coord;
    endpoint.local = pin;
    endpoint.setPinDirection(fpga::TILE_PIN_INPUT);
    suffix.push_back(endpoint);
}

// Keep the longest diagnostic fragment sequence reached by this terminal search.
// Called by RouteEndpoints::TerminalSearch::run() and its predecessor callback.
void RouteEndpoints::TerminalSearch::retainTypedDiagnostic(
    const LocalNodePath &path, const LocalSearchNode *blocked,
    fpga::Tile &target, int pin, BackwardTakeoffRoute &result)
{
    if ((path.size == 1 && !blocked) ||
        path.size + (blocked ? 1 : 0) < result.diagnostic_fragments.size())
        return;
    auto &diagnostic = result.diagnostic_fragments;
    diagnostic.clear();
    if (blocked)
        diagnostic.push_back(typedEndpointEdge(*blocked, path.node));
    appendSuffix(path, target, pin, diagnostic);
    const auto &failure = blocked ? *blocked : path.node;
    result.failure_tile = failure.tile;
    result.failure_dst = failure.type == fpga::CB_NODE_DST ? failure.node : -1;
}

// Match a typed ingress against the already tried compact paths.
// Called by RouteEndpoints::TerminalSearch::run().
// An exact match requires the DST and both ordered JOINT identities.
bool RouteEndpoints::TerminalSearch::triedCompactPath(
    int dst, const LocalNodePath &path, fpga::Tile &target, int pin)
{
    if (path.size > 3 || path.node.tile != &target ||
        (path.parent && path.node.type != fpga::CB_NODE_JOINT) ||
        (path.size == 3 &&
         (path.parent->node.tile != &target ||
          path.parent->node.type != fpga::CB_NODE_JOINT)))
        return false;
    const int joint = path.size == 3 ? path.parent->node.node
                    : path.size == 2 ? path.node.node : -1;
    const int joint2 = path.size == 3 ? path.node.node : -1;
    const auto &entries = localSearchEntries(*target.cb_type, pin);
    return visitSearchRange(0, entries.size(), [&](size_t index)
    {
        const auto &entry = entries[index];
        return entry.dst == dst && entry.joint == joint && entry.joint2 == joint2;
    });
}

// Check exact occupancy and packed-input reservations on a predecessor.
// Called by RouteEndpoints::TerminalSearch::run().
bool RouteEndpoints::TerminalSearch::available(
    const LocalSearchNode &node, fpga::Tile &target, int pin) const
{
    auto &tile = *node.tile;
    const auto &cb = docking->driverState(tile);
    switch (node.type)
    {
    case fpga::CB_NODE_LOCAL:
        return !cb.local_busy.nodes.testBit(node.node) && !tile.isPinNodeLeased(node.node) &&
               ((&tile == &target && node.node == pin) || !inputLocalReserved(tile, node.node));
    case fpga::CB_NODE_JOINT:
        return !cb.joint_busy.nodes.testBit(node.node);
    case fpga::CB_NODE_SRC:
        return !cb.src_busy.nodes.testBit(node.node);
    case fpga::CB_NODE_DST:
        return !cb.dst_busy.nodes.testBit(node.node);
    default:
        return false;
    }
}

void RouteEndpoints::TerminalSearch::buildDepthBounds(
    fpga::Tile &target, const NodeMask &pins, BackwardResolveIndex &index,
    const RouteOvershoot *overshoot, fpga::Coord corridor_target, BackwardRouteDepth &depth) const
{
    constexpr size_t unreachable = std::numeric_limits<size_t>::max();
    struct Node
    {
        std::vector<size_t> toward_sink;
        size_t distance = unreachable;
    };
    absl::flat_hash_map<BackwardRouteDepth::LandingNode, size_t> numbers;
    std::vector<Node> graph;
    std::map<size_t, std::vector<size_t>> reached;
    const auto &incoming = index.incomingLocals();
    bool complete = true;
    const auto inspect = [&](const auto &self, const LocalSearchNode &node,
                             std::optional<size_t> next) -> void
    {
        if (!complete || !node.tile || !node.tile->cb_type ||
            !withinSearchWindow(node.tile->coord, target.coord, index.radius))
            return;
        auto *tile = node.tile;
        const auto enter = [&](const LocalArcPath &arc)
        {
            const LocalSearchNode node{tile, arc.type, arc.node};
            const int pin = node.tile == &target && pins.testBit(node.node) ? node.node : -1;
            if (!available(node, target, pin) ||
                (node.type == fpga::CB_NODE_JOINT &&
                 (node.tile == &target ? reserved_terminal_joints
                                       : fpga::packedInputJointReservations(*node.tile)).testBit(node.node)))
                return SearchStep::stop;
            const auto [entry, added] = numbers.try_emplace({node.tile, node.type, node.node}, graph.size());
            const size_t id = entry->second;
            if (added)
                graph.emplace_back();
            if (arc.parent)
                graph[id].toward_sink.push_back(numbers.at({node.tile, arc.parent->type, arc.parent->node}));
            else if (next)
                graph[id].toward_sink.push_back(*next);
            if (!added)
                return SearchStep::stop;
            if (remaining_expansions == 0 || docking->searchStopped() || !routeSearchHasStackRoom())
            {
                complete = false;
                return SearchStep::done;
            }
            RouteSearchBudget::expired(depth.budget);
            --remaining_expansions;
            countRouteSearchExpansion(RouteSearchEngine::backward_join);
            const auto at = node.tile->coord;
            if (node.type == fpga::CB_NODE_DST)
            {
                const auto resolved = resolveBackwardSources(index, {at.x, at.y, node.node}, true);
                if ((resolved && !resolved->empty()) || node.tile->incoming_dst_nodes.testBit(node.node))
                {
                    // A Landing cannot start before a JUMP reaches its DST. Include
                    // unavoidable earlier JUMPs in the same lower bound as local depth.
                    size_t minimum = 0;
                    while (minimum < depth.limit &&
                           !depth.within_driver_hops(*node.tile, minimum + 1))
                        ++minimum;
                    graph[id].distance = minimum;
                    reached[minimum].push_back(id);
                    return SearchStep::stop;
                }
            }
            return SearchStep::expand;
        };
        // Record all directed edges, including another path to an already expanded node.
        // Called by traverseLocalArcs() when measuring distances for the next backward STEP.
        const auto links = [&](const LocalArcPath &node)
        {
            const auto at = tile->coord;
            const auto id = numbers.at({tile, node.type, node.node});
            if (const auto sources = incoming.find({at.x, at.y, node.type, node.node}); sources != incoming.end())
                for (const auto &source : sources->second)
                {
                    if (overshoot && source.tile && source.tile != tile &&
                        overshoot->rejects(target.coord, at, source.tile->coord, corridor_target))
                    {
                        depth.landing_excluded_by_overshoot = true;
                        continue;
                    }
                    self(self, {source.tile, fpga::CB_NODE_LOCAL, source.local}, id);
                    if (!complete)
                        return true;
                }
            return false;
        };
        // Continue the depth measurement across dedicated links.
        // Called by traverseLocalArcs() after processing a local node.
        // Link sources may differ in position and overshoot.
        traverseLocalArcs(*tile->cb_type, LocalSearchDirection::input, {node.type, node.node}, enter, links);
    };
    // Record the reachable predecessor graph once without imposing the active path's temporary leases.
    // Called for each mapped input pin and recursively for every distinct typed predecessor.
    pins.for_each_set_bit([&](int pin)
    {
        inspect(inspect, {&target, fpga::CB_NODE_LOCAL, pin}, std::nullopt);
        return !complete;
    });
    depth.landing_bounds_ready = true;
    if (!complete)
        return;

    // Process shorter prefixes first so a long detour cannot mark a shared node first.
    while (!reached.empty())
    {
        auto layer = reached.extract(reached.begin());
        for (size_t id : layer.mapped())
        {
            RouteSearchBudget::expired(depth.budget);
            const auto &node = graph[id];
            if (node.distance != layer.key())
                continue;
            for (const size_t next : node.toward_sink)
                if (graph[next].distance > node.distance + 1)
                {
                    graph[next].distance = node.distance + 1;
                    reached[node.distance + 1].push_back(next);
                }
        }
    }
    depth.minimum_depth.reserve(numbers.size());
    for (const auto &[node, id] : numbers)
        depth.minimum_depth.emplace(node, graph[id].distance);
}
// Compute a lower bound for Landing length using free typed connectivity toward the mapped sink pins.
// Called by visitBackwardTerminals() once per fixed-driver search.

// Log the Tile and typed node at a backward ingress.
// Called by RouteEndpoints::TerminalSearch::enter().
void RouteEndpoints::TerminalSearch::debug_ingress(std::ostream *out, fpga::Tile &tile,
                                            fpga::CBNodeNameType type, int node)
{
    if (out)
        *out << "BACKWARD_INGRESS tile=(" << tile.coord.x << ',' << tile.coord.y
             << ") type=" << static_cast<int>(type) << " node=" << node << '\n';
}

SearchStep RouteEndpoints::TerminalSearch::enter(
    const LocalNodePath &path, fpga::Tile &target, BackwardResolveIndex &index,
    std::ostream *decisions, BackwardTakeoffRoute &result, bool &stopped, int pin,
    BackwardRouteDepth *depth) const
{
    if (docking->searchStopped() ||
        remaining_expansions == 0)
    {
        result.expansion_limit_reached = remaining_expansions == 0;
        stopped = true;
        return SearchStep::done;
    }

    --remaining_expansions;
    countRouteSearchExpansion(RouteSearchEngine::backward_join);
    const auto &current = path.node;
    if (path.parent)
        debug_ingress(decisions, *current.tile, current.type, current.node);
    if (current.type != fpga::CB_NODE_DST)
        return SearchStep::expand;

    const auto at = current.tile->coord;
    const auto incoming = resolveBackwardSources(index, {at.x, at.y, current.node}, true);
    if ((!depth || depth->ingress_has_work(*current.tile, current.node)) &&
        ((incoming && !incoming->empty()) || current.tile->incoming_dst_nodes.testBit(current.node)))
    {
        // The same Tile-distance bound used by the trace can rule out an external
        // ingress before we build its suffix and temporarily lease its nodes.
        // Neither the mapped input pin nor its incoming DST is an intermediate node.
        const size_t landing_depth = path.size - 2;
        const bool fits_step = !depth || current.tile == &target ||
            (landing_depth < depth->limit &&
             depth->within_driver_hops(*current.tile, depth->limit - landing_depth));
        if (fits_step)
        {
            BackwardTerminalIngress ingress{current.tile, current.node, pin};
            ingress.nodes.reserve(path.size);
            ingress.suffix.reserve(path.size);
            appendNodes(path, ingress.nodes);
            appendSuffix(path, target, pin, ingress.suffix);
            if (docking->visitLeasedIngress(ingress, target, visitor))
                return SearchStep::done;
        }
        else
            depth->cutoff = true;
    }

    // Offer a marked DST only for an exact source anchor.
    return current.tile->cb.dst_deadend.nodes.testBit(current.node)
               ? SearchStep::stop : SearchStep::expand;
}
// Offer a physical DST ingress within the current STEP and charge typed search work.
// Called by RouteEndpoints::TerminalSearch::run().

// Search typed Landing with live reservations and the free physical entry mask.
// Called by RouteEndpoints::visitBackwardTerminals().
bool RouteEndpoints::TerminalSearch::run(
    fpga::Tile &target, BackwardResolveIndex &index, std::ostream *decisions,
    BackwardTakeoffRoute &result, bool &stopped, int pin, fpga::Coord corridor_target,
    const RouteOvershoot *overshoot, const NodeMask &physical_joints,
    absl::FunctionRef<bool()> external_ingress_possible, BackwardRouteDepth *depth) const
{
    if (target.isPinNodeLeased(pin))
        return false;
    // Keep room in the shared trace allowance to prove an occupied Landing.
    size_t remaining_ingress_expansions =
        route_detail::full_search_states_per_hop * searchHopLimit(fpga::ROUTE_DIAGNOSTIC_RADIUS);
    const auto enter_path = [&](const LocalNodePath &path)
    {
        if (remaining_ingress_expansions == 0)
            return SearchStep::done;
        --remaining_ingress_expansions;
        return enter(path, target, index, decisions, result, stopped, pin, depth);
    };
    std::optional<bool> has_external_ingress;
    const auto can_follow = [&](const LocalNodePath &path, const LocalSearchNode &node)
    {
        if (node.tile == &target && !reachable_from_ingress[node.type].testBit(node.node))
            return false;
        if (node.type == fpga::CB_NODE_JOINT &&
            (node.tile == &target ? reserved_terminal_joints.testBit(node.node)
                                  : fpga::packedInputJointReservations(*node.tile).testBit(node.node)))
            return false;
        if (node.type == fpga::CB_NODE_DST && node.tile == &target &&
            triedCompactPath(node.node, path, target, pin))
            return false;
        if (!available(node, target, pin))
        {
            retainTypedDiagnostic(path, &node, target, pin, result);
            return false;
        }

        if (overshoot && node.tile != path.node.tile &&
            overshoot->rejects(target.coord, path.node.tile->coord, node.tile->coord, corridor_target))
            return false;
        if (path.node.tile == &target && node.tile != &target)
        {
            if (!has_external_ingress)
                has_external_ingress = external_ingress_possible();
            return *has_external_ingress;
        }

        return true;
    };
    // Follow free predecessors and rule out disconnected external LOCAL chains.
    // Called by searchLocalPaths() for each typed Landing edge.
    const auto exhausted = [&](const LocalNodePath &path)
    {
        retainTypedDiagnostic(path, nullptr, target, pin, result);
    };
    const auto stop_learning = [&]
    {
        return docking->searchStopped() || remaining_ingress_expansions == 0 ||
               remaining_expansions == 0;
    };
    // The index radius bounds topology lookup. The trace corridor bounds each resolved LOCAL link.
    // Start the angle-guided trace only after Landing reaches an eligible incoming DST.
    const LocalPathSearch search{
        .target = target.coord,
        .radius = index.radius,
        .incoming = &index,
        .enter = enter_path,
        .available = can_follow,
        .exhausted = exhausted,
        .stopped = stop_learning,
        .root_reserved_joints = &reserved_terminal_joints,
        .dst_callback_runs_nested_search = true,
        .physical_target_joints = physical_joints != NodeMask{} ? &physical_joints : nullptr,
        .depth = depth,
    };
    const bool joined = searchLocalPaths(search, {{&target, fpga::CB_NODE_LOCAL, pin}, nullptr});
    if (!joined && result.success)
    {
        result.success = false;
        result.fragments.clear();
    }
    return joined;
}
// Trace typed Landing and use external LOCAL links if a physical arrival may be reachable.
// Called by RouteEndpoints::visitBackwardTerminals() after the compact entries.

// Present the caller's explicit driver view only at the RouteEndpoints boundary.
// Called by RouteEndpoints::visitLeasedIngress().
// Every saved state belongs to a different Tile whose leases must be installed.
RouteEndpoints::DriverStateScope::DriverStateScope(const RouteEndpoints &docking)
{
    if (docking.driver_state)
        for (const auto &[tile, state] : *docking.driver_state)
            if (tile)
            {
                const auto &live = tile->cb;
                saved.push_back({tile, live, {
                    live.src_busy.nodes & ~state.src_busy.nodes,
                    live.dst_busy.nodes & ~state.dst_busy.nodes,
                    live.local_busy.nodes & ~state.local_busy.nodes,
                    live.joint_busy.nodes & ~state.joint_busy.nodes}});
                tile->cb.restoreLeases(state);
            }

}

// Restore the saved driver Tile leases in reverse order.
// Called on scope exit in RouteEndpoints::visitLeasedIngress().
// Restore operations follow the reverse order of the saved Tile states.
RouteEndpoints::DriverStateScope::~DriverStateScope()
{
    release();
}

void RouteEndpoints::DriverStateScope::release()
{
    if (!active)
        return;
    for (auto at = saved.rbegin(); at != saved.rend(); ++at)
        at->tile->cb.restoreLeases(at->live);
    active = false;
}
// Suspend the explicit occupancy projection while real routing inspects live leases.
// Called by visitLeasedIngress() and the DriverStateScope destructor.
// Each restored snapshot belongs to a separate Crossbar.

void RouteEndpoints::DriverStateScope::reapply()
{
    for (auto &[tile, live, released] : saved)
    {
        live = tile->cb;
        tile->cb.src_busy.nodes &= ~released[0];
        tile->cb.dst_busy.nodes &= ~released[1];
        tile->cb.local_busy.nodes &= ~released[2];
        tile->cb.joint_busy.nodes &= ~released[3];
    }
    active = true;
}
// Reapply the lease releases in a driver projection over current live occupancy.
// Called by visitLeasedIngress() after a rejected driver candidate.
// Each projected Crossbar has an independent live snapshot that must be recovered on exit.

// Access the exact typed occupancy bit used by an ingress path.
// Called by RouteEndpoints::TerminalLeaseScope::~TerminalLeaseScope(), RouteEndpoints::visitLeasedIngress() and ForwardJoinSearch::next().
NodeMask &RouteEndpoints::terminalMask(fpga::Tile &tile, fpga::CBNodeNameType type)
{
    return terminalMask(tile.cb, type);
}

// Access a typed node mask in a caller-supplied occupancy view.
// Called by terminalMask() and RouteDesign::routeOutTry().
NodeMask &RouteEndpoints::terminalMask(fpga::CBState &state, fpga::CBNodeNameType type)
{
    switch (type)
    {
    case fpga::CB_NODE_LOCAL:
        return state.local_busy.nodes;
    case fpga::CB_NODE_JOINT:
        return state.joint_busy.nodes;
    case fpga::CB_NODE_DST:
        return state.dst_busy.nodes;
    default:
        return state.src_busy.nodes;
    }

}

// Release the terminal nodes claimed by this scope.
// Called on scope exit in RouteEndpoints::visitLeasedIngress().
// Each lease refers to a specific Tile, node type and bit.
RouteEndpoints::TerminalLeaseScope::~TerminalLeaseScope()
{
    release();
}

void RouteEndpoints::TerminalLeaseScope::release()
{
    if (leased)
        for (const auto &node : nodes)
            terminalMask(*node.tile, node.type).clearBit(node.node);
    leased = false;
}
// Release the temporary leases of one backward Landing path.
// Called by visitLeasedIngress() and the TerminalLeaseScope destructor.
// Each ingress node belongs to an individual Tile and occupancy mask.

// Lease only the selected ingress nodes; the recursive trace leases each hop.
// Called by RouteEndpoints::TerminalSearch::enter(), RouteEndpoints::visitBackwardTerminals() and TraceRouteBackward::run().
// Each ingress node has its own lease mask and must be checked before the branch is claimed.
bool RouteEndpoints::visitLeasedIngress(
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
    if (!commit_reached_driver)
        return visitor(ingress);

    const auto release = [&]
    {
        leases.release();
        view.release();
    };
    // Expose the live occupancy behind the temporary Landing and driver projection.
    // Called by TracePathLeases before approving a reached placement.
    const auto reacquire = [&]
    {
        view.reapply();
        if (std::ranges::any_of(ingress.nodes, [&](const auto &node)
        {
            return terminalMask(*node.tile, node.type).testBit(node.node);
        }))
            return false;
        for (const auto &node : ingress.nodes)
            terminalMask(*node.tile, node.type).setBit(node.node);
        leases.leased = true;
        return true;
    };
    // Recover the projected Landing if its nodes are still available after the rejected placement.
    // Called by TracePathLeases.
    // Each node in this typed ingress has a separate lease.
    TracePathLeases scope{nullptr, release, reacquire};
    auto scoped_ingress = ingress;
    scoped_ingress.trace_leases = &scope;
    return visitor(scoped_ingress);
}

// Describe one compact DST-to-LOCAL connection and the nodes it must lease.
// Called by RouteEndpoints::visitBackwardTerminals() and visitTrunkLanding().
BackwardTerminalIngress RouteEndpoints::compactIngress(
    fpga::Tile &tile, int pin, const fpga::CBType::TerminalEntry &entry)
{
    BackwardTerminalIngress ingress{&tile, entry.dst, pin};
    ingress.nodes.push_back({&tile, fpga::CB_NODE_DST, entry.dst});
    ingress.nodes.push_back({&tile, fpga::CB_NODE_LOCAL, pin});
    if (entry.joint >= 0)
        ingress.nodes.push_back({&tile, fpga::CB_NODE_JOINT, entry.joint});
    if (entry.joint2 >= 0)
        ingress.nodes.push_back({&tile, fpga::CB_NODE_JOINT, entry.joint2});
    const auto suffix = terminalWires(tile, pin, entry);
    ingress.suffix.assign(suffix.begin(), suffix.end());
    ingress.suffix.back().setPinDirection(fpga::TILE_PIN_INPUT);
    return ingress;
}

static std::array<NodeMask, fpga::CB_NODE_DST + 1>
terminalNodesReachableFromIngress(fpga::Tile &target, const NodeMask &pins,
                                  BackwardResolveIndex &index, const RouteEndpoints &endpoints,
                                  const NodeMask &reserved_terminal_joints, NodeMask &physical_pins,
                                  NodeMask &physical_joints,
                                  std::array<NodeMask, fpga::CB_NODE_DST + 1> &physical_blockers)
{
    using namespace fpga;
    auto &crossbar = *target.cb_type;
    crossbar.ensureDerivedMasks();
    const auto &state = endpoints.driverState(target);
    std::array<NodeMask, CB_NODE_DST + 1> blocked;
    blocked[CB_NODE_LOCAL] = state.local_busy.nodes | target.pin_state.leased_nodes;
    for (const auto &reservation : target.input_local_reservations)
        if (!pins.testBit(reservation.first))
            blocked[CB_NODE_LOCAL].setBit(reservation.first);
    blocked[CB_NODE_JOINT] = state.joint_busy.nodes | reserved_terminal_joints;
    blocked[CB_NODE_SRC] = state.src_busy.nodes;
    blocked[CB_NODE_DST] = state.dst_busy.nodes;
    std::array<NodeMask, CB_NODE_DST + 1> reachable;
    bool scanning_physical_entries = true;
    const auto mark = [&](CBNodeNameType type, int node)
    {
        auto &nodes = reachable[type];
        if (nodes.testBit(node))
            return SearchStep::stop;
        if (blocked[type].testBit(node))
        {
            if (scanning_physical_entries)
                physical_blockers[type].setBit(node);
            return SearchStep::stop;
        }
        nodes.setBit(node);
        return SearchStep::expand;
    };
    // Collect the free successor component and the first blockers of each physical path.
    // Called by traverseLocalNodes() from both JUMP and dedicated LOCAL entries.
    const auto mark_from = [&](CBNodeNameType kind, int id)
    {
        traverseLocalNodes(crossbar, LocalSearchDirection::output, kind, id, mark);
    };
    auto free_dsts = crossbar.valid_dst_nodes & ~blocked[CB_NODE_DST];
    const bool has_incoming_mask = target.incoming_dst_nodes != NodeMask{};
    if (has_incoming_mask)
        free_dsts &= target.incoming_dst_nodes;
    free_dsts.for_each_set_bit([&](int dst)
    {
        if (has_incoming_mask)
            mark_from(CB_NODE_DST, dst);
        else if (const auto sources = resolveBackwardSources(index,
                     {target.coord.x, target.coord.y, dst}, true);
                 sources && !sources->empty())
            mark_from(CB_NODE_DST, dst);
        return false;
    });
    physical_pins = pins & reachable[CB_NODE_LOCAL];
    physical_joints = reachable[CB_NODE_JOINT];
    scanning_physical_entries = false;
    const auto &incoming = index.incomingLocals();
    if (!incoming.empty())
    {
        // Find dedicated arrivals on the mapped pins and their Crossbar predecessors.
        std::array<NodeMask, CB_NODE_DST + 1> inspected;
        const auto at = target.coord;
        const auto inspect = [&](auto &visit, CBNodeNameType kind, int id) -> void
        {
            traverseLocalNodes(crossbar, LocalSearchDirection::input, kind, id, [&](CBNodeNameType type, int node)
            {
                auto &nodes = inspected[type];
                if (nodes.testBit(node))
                    return SearchStep::stop;
                nodes.setBit(node);
                const auto sources = incoming.find({at.x, at.y, type, node});
                if (sources != incoming.end())
                {
                    mark_from(type, node);
                    // A resolved LOCAL link can also connect two nodes in this Tile.
                    for (const auto &source : sources->second)
                        if (source.tile == &target)
                        {
                            mark_from(CB_NODE_LOCAL, source.local);
                            visit(visit, CB_NODE_LOCAL, source.local);
                        }
                }
                return SearchStep::expand;
            });
        };
        // Add the outputs of dedicated links that feed an input or one of its predecessors.
        // Called for each input pin and recursively for dedicated links within this Tile.
        // Every incoming link has a separate source Tile and LOCAL number.
        pins.for_each_set_bit([&](int pin)
        {
            inspect(inspect, CB_NODE_LOCAL, pin);
            return false;
        });
    }
    return reachable;
}
// Find free typed nodes and blockers, retaining the pin and JOINT masks from physical DSTs.
// Called by RouteEndpoints::visitBackwardTerminals() for noncompact ingress.

static void retainBlockedPhysicalIngress(
    const RouteEndpoints::TerminalSearch &search, fpga::Tile &target, NodeMask pins,
    const std::array<NodeMask, fpga::CB_NODE_DST + 1> &physical_blockers,
    BackwardTakeoffRoute &result)
{
    using namespace fpga;
    if (pins == NodeMask{} ||
        std::ranges::none_of(physical_blockers, [](const NodeMask &mask) { return mask != NodeMask{}; }))
        return;
    const auto stopped = [&] { return search.docking->searchStopped() || search.remaining_expansions == 0; };
    visitSearchNodes(*target.cb_type, CB_NODE_LOCAL, pins, [&](int pin)
    {
        if (stopped())
            return true;
        if (!search.available({&target, CB_NODE_LOCAL, pin}, target, pin))
            return false;

        std::array<NodeMask, CB_NODE_DST + 1> inspected;
        const auto enter = [&](const LocalNodePath &path)
        {
            if (path.parent && physical_blockers[path.node.type].testBit(path.node.node))
            {
                search.retainTypedDiagnostic(*path.parent, &path.node, target, pin, result);
                return SearchStep::stop;
            }
            if (stopped())
                return SearchStep::done;
            auto &seen = inspected[path.node.type];
            if (seen.testBit(path.node.node))
                return SearchStep::stop;
            seen.setBit(path.node.node);
            --search.remaining_expansions;
            countRouteSearchExpansion(RouteSearchEngine::backward_join);
            return SearchStep::expand;
        };
        // Report reachable blockers without tracing any physical predecessor.
        // Called by searchLocalPaths() for each distinct node in the sink Crossbar.

        const auto available = [&](const LocalNodePath &, const LocalSearchNode &node)
        {
            return physical_blockers[node.type].testBit(node.node) ||
                ((node.type != CB_NODE_JOINT || !search.reserved_terminal_joints.testBit(node.node)) &&
                 search.available(node, target, pin));
        };
        // Follow free predecessors up to the physical ingress blockers.
        // Called by searchLocalPaths() while reconstructing the diagnostic suffix.

        const LocalPathSearch diagnostic{
            .target = target.coord,
            .radius = 0,
            .incoming = nullptr,
            .enter = enter,
            .available = available,
            .exhausted = [](const LocalNodePath &) {},
            .stopped = stopped,
            .check_joint_deadends = false,
        };
        searchLocalPaths(diagnostic, {{&target, CB_NODE_LOCAL, pin}, nullptr});
        return !result.diagnostic_fragments.empty();
    });
}
// Reconstruct a diagnostic suffix to a blocker already reached by physical ingress.
// Called by RouteEndpoints::visitBackwardTerminals() after free entries fail.

static bool localIngressMayReachJump(const RouteEndpoints::TerminalSearch &search,
    fpga::Tile &target, int pin, BackwardResolveIndex &index, fpga::Coord corridor_target,
    const RouteOvershoot *overshoot, bool &excluded_local_predecessor,
    bool require_external_link = false)
{
    using namespace fpga;
    // Use the allowance on distinct nodes before enumerating paths through them.
    // Leave a short trace available when the component does have a physical ingress.
    const size_t trace_reserve = std::min(route_detail::fixed_trace_budget / 2,
                                         search.remaining_expansions / 2);
    size_t work_left = std::min(route_detail::full_search_states_per_hop,
                                search.remaining_expansions - trace_reserve);
    std::array<absl::flat_hash_set<BackwardLocalKey, BackwardLocalKeyHash>, 2> visited;
    const auto &incoming = index.incomingLocals();
    const auto walk = [&](const auto &self, Tile &tile, CBNodeNameType type, int node,
                          bool used_external_link) -> bool
    {
        const auto enter = [&](CBNodeNameType type, int node)
        {
            if ((&tile == &target && !search.reachable_from_ingress[type].testBit(node)) ||
                (type == CB_NODE_JOINT && (&tile == &target ? search.reserved_terminal_joints.testBit(node)
                    : fpga::packedInputJointReservations(tile).testBit(node))) ||
                !search.available({&tile, type, node}, target, pin) ||
                !visited[used_external_link].insert({tile.coord.x, tile.coord.y, type, node}).second)
                return SearchStep::stop;
            if (!work_left || !routeSearchHasStackRoom() || search.docking->searchStopped())
                return SearchStep::done;
            --work_left;
            --search.remaining_expansions;
            countRouteSearchExpansion(RouteSearchEngine::backward_join);
            if (type == CB_NODE_DST && (used_external_link || !require_external_link))
            {
                if (tile.incoming_dst_nodes.testBit(node))
                    return SearchStep::done;
                if (tile.incoming_dst_nodes == NodeMask{})
                    if (const auto sources = resolveBackwardSources(index, {tile.coord.x, tile.coord.y, node}, true);
                        sources && !sources->empty())
                        return SearchStep::done;
            }
            return SearchStep::expand;
        };
        const auto follow_links = [&](CBNodeNameType type, int node)
        {
            const auto sources = incoming.find({tile.coord.x, tile.coord.y, type, node});
            return sources != incoming.end() && std::ranges::any_of(sources->second, [&](const auto &source)
            {
                if (!source.tile || !source.tile->cb_type ||
                    !withinSearchWindow(source.tile->coord, target.coord, index.radius))
                    return false;
                if (overshoot && source.tile != &tile &&
                    overshoot->rejects(target.coord, tile.coord, source.tile->coord, corridor_target))
                {
                    excluded_local_predecessor = true;
                    return false;
                }
                return self(self, *source.tile, CB_NODE_LOCAL, source.local,
                            used_external_link || (require_external_link && source.tile != &tile));
            });
        };
        // Continue across eligible dedicated LOCAL links after trying the local arcs.
        // Called by traverseLocalNodes() for each exhausted predecessor.
        return traverseLocalNodes(*tile.cb_type, LocalSearchDirection::input, type, node, enter, follow_links);
    };
    // Visit distinct available nodes and check for a physical DST beyond the dedicated links.
    // Called for the mapped input and recursively for typed predecessors of the current node.
    return walk(walk, target, CB_NODE_LOCAL, pin, false);
}
// Check typed predecessors for a physical arrival, optionally requiring an external LOCAL link.
// Called by RouteEndpoints::visitBackwardTerminals() before enumerating dedicated LOCAL Landing paths.

void RouteEndpoints::visitBackwardTerminals(
    fpga::Tile &target, NodeMask pins, fpga::Coord source_hint,
    BackwardResolveIndex &index, std::ostream *decisions,
    BackwardTakeoffRoute &result, bool &stopped, size_t &remaining_expansions,
    const NodeMask &reserved_terminal_joints,
    const std::function<bool(const BackwardTerminalIngress &)> &visitor,
    const RouteOvershoot *overshoot,
    std::optional<fpga::Coord> fixed_driver_position, BackwardRouteDepth *depth) const
{
    const auto *direction_masks = index.incomingDirections(target);
    bool may_have_ingress = false;
    bool excluded_local_predecessor = false;
    const auto visit_compact = [&](const BackwardTerminalIngress &ingress)
    {
        may_have_ingress = true;
        return visitor(ingress);
    };
    // Remember that a compact ingress reached the physical trace.
    // Passed to visitLeasedIngress() for each usable compact entry.
    visitSearchNodes(*target.cb_type, fpga::CB_NODE_LOCAL, pins, [&](int pin)
    {
        if (target.isPinNodeLeased(pin))
            return false;
        return visitLandingEntriesByAngle(target, pin, source_hint, direction_masks, [&](int dst)
        {
            return target.incoming_dst_nodes.testBit(dst) ||
                   bool(resolveBackwardSources(index, {target.coord.x, target.coord.y, dst}, true));
        }, [&](const fpga::CBType::TerminalEntry &entry)
        {
            if (!terminalEntryAvoidsReservedJoints(entry.joint, entry.joint2, reserved_terminal_joints) ||
                !canUseLocalInput(driverState(target), entry.dst, pin, {entry.joint, entry.joint2}))
                return false;
            auto ingress = compactIngress(target, pin, entry);
            return visitLeasedIngress(ingress, target, visit_compact);
        }, [&] { return stopped || result.success; });
        // Test current occupancy for each distinct Landing, including after a rejected continuation.
        // Called by visitCompactLandingEntries() under the blocking reverse search.
    });

    if (result.success || stopped)
        return;

    NodeMask physical_pins, physical_joints;
    std::array<NodeMask, fpga::CB_NODE_DST + 1> physical_blockers;
    const auto reachable = terminalNodesReachableFromIngress(target, pins, index, *this,
        reserved_terminal_joints, physical_pins, physical_joints, physical_blockers);
    TerminalSearch typed_walk{this, visitor, remaining_expansions, reserved_terminal_joints, reachable};
    const fpga::Coord corridor_target = fixed_driver_position.value_or(source_hint);
    if (depth && !depth->first_pass && !depth->landing_bounds_ready)
        typed_walk.buildDepthBounds(target, pins, index, overshoot, corridor_target, *depth);
    if (depth)
        excluded_local_predecessor |= depth->landing_excluded_by_overshoot;
    visitSearchNodes(*target.cb_type, fpga::CB_NODE_LOCAL, pins, [&](int pin)
    {
        if (depth)
        {
            const auto &bounds = depth->minimum_depth;
            const auto minimum = bounds.find({&target, fpga::CB_NODE_LOCAL, pin});
            if (minimum != bounds.end())
            {
                if (minimum->second == std::numeric_limits<size_t>::max())
                    return false;
                if (minimum->second > depth->limit)
                {
                    depth->cutoff = true;
                    return false;
                }
            }
        }
        const bool same_tile_ingress = physical_pins.testBit(pin);
        if (!reachable[fpga::CB_NODE_LOCAL].testBit(pin) ||
            (!same_tile_ingress && !localIngressMayReachJump(typed_walk, target, pin, index,
                corridor_target, overshoot, excluded_local_predecessor)))
            return false;
        const auto external_ingress_possible = [&]
        {
            return !same_tile_ingress || localIngressMayReachJump(typed_walk, target, pin, index,
                corridor_target, overshoot, excluded_local_predecessor, true);
        };
        // Check external Landing when a same-Tile arrival can coexist with disconnected LOCAL links.
        // Called by TerminalSearch::run() at the first eligible external predecessor.
        may_have_ingress = true;
        return typed_walk.run(target, index, decisions, result, stopped, pin, corridor_target,
                              overshoot, physical_joints, external_ingress_possible, depth);
    });
    result.free_terminal_ingress_disconnected =
        !excluded_local_predecessor && !may_have_ingress && !(depth && depth->cutoff) && !searchStopped();
    if (!result.success && !stopped && result.diagnostic_fragments.empty())
        retainBlockedPhysicalIngress(typed_walk, target, pins & ~reachable[fpga::CB_NODE_LOCAL],
                                     physical_blockers, result);
}
// Try live compact and typed entries and report a disconnection when the corridor omitted no LOCAL predecessor.
// Called by TraceRouteBackward::run(), RouteDesign::routeFanoutConnection().

// Visit the exact incoming physical arcs used by reverse tracing.
// Called by searchBackwardComponent(), traceMovingConnectionImpl() and backwards_resolve.cpp.
void visitBackwardPhysicalSources(
    BackwardResolveIndex &index, fpga::Coord at, fpga::CBNodeNameType type,
    int node, const VisitIncomingSource &visit)
{
    if (type == fpga::CB_NODE_DST)
    {
        if (const auto sources =
                resolveBackwardSources(index, {at.x, at.y, node}, true))
            visitSearchRange(0, sources->size(), [&](size_t at)
            {
                const auto &source = (*sources)[at];
                if (source.tile)
                    visit(source.tile->coord, fpga::CB_NODE_SRC, source.src);
                return false;
            });
    }

    const auto &locals = index.incomingLocals();
    const auto sources = locals.find({at.x, at.y, type, node});
    if (sources != locals.end())
        visitSearchRange(0, sources->second.size(), [&](size_t at)
        {
            const auto &source = sources->second[at];
            if (source.tile)
                visit(source.tile->coord, fpga::CB_NODE_LOCAL, source.local);
            return false;
        });
}

using namespace fpga;

static Wire replacementEdge(ReplacementEndpoint from, ReplacementEndpoint to)
{
    Wire edge;
    edge.type = Wire::WIRE_ROUTE_EDGE;
    edge.from = from.tile;
    edge.to = to.tile;
    edge.from_node_type = from.type;
    edge.from_node = from.node;
    edge.to_node_type = to.type;
    edge.to_node = to.node;
    return edge;
}
// Represent the proved numeric arc in the ordinary route format.
// Called by searchReplacementPath() for Crossbar arcs and resolved JUMPs.

bool countReplacementTileVisits(std::span<const Wire> route, const Tile *&previous,
                                ReplacementTileVisits &visits)
{
    const auto append = [&](Coord coord)
    {
        const auto *tile = Device::current().getTile(coord.x, coord.y);
        if (!tile || tile == previous)
            return true;
        previous = tile;
        return ++visits[tile] <= RouteTileVisit::limit;
    };
    // Count a new entrance beyond the current Crossbar.
    // Called for both ends of each retained fragment.
    return std::ranges::all_of(route, [&](const Wire &fragment)
    {
        return append(fragment.from) && append(fragment.to);
    });
}
// Count consecutive physical entrances in a retained prefix or tail once.
// Called by searchReplacementPath() for the prefix and proveTransitReturn() for the tail.
// Counting a new entrance requires the preceding fragment's last Crossbar.

constexpr size_t quick_replacement_depth = 2;
constexpr size_t short_replacement_depth = 12;

static bool searchReplacementPath(ReplacementEndpoint first, ReplacementEndpoint last,
    const rtl::NetRouteBinding &binding, const RouteMasksByTile &released,
    const RouteMasksByTile &claimed, const RouteOvershoot &overshoot, std::vector<Wire> &path,
    RouteSearchBudget &budget, absl::FunctionRef<bool()> cancelled, size_t max_depth,
    ReplacementProofWork *diagnostic_work, ReplacementTileVisits retained_visits,
    std::span<const std::span<const Wire>> shared_detours)
{
    if (cancelled())
        return false;
    // The current cut may affect multiple sinks with exactly the same original prefix.
    // Expose their common detour to this root, checking each shared edge below.
    RouteMasksByTile projected;
    if (!shared_detours.empty())
    {
        projected = claimed;
        for (const auto detour : shared_detours)
            for (const auto &edge : detour)
                projected[edge.to][edge.to_node_type].clearBit(edge.to_node);
    }
    const auto &reserved = shared_detours.empty() ? claimed : projected;
    const size_t prefix = path.size();
    const auto shares_prefix = [&](size_t begin)
    {
        if (shared_detours.empty())
            return true;
        for (size_t i = begin; i < path.size(); ++i)
        {
            const auto &edge = path[i];
            const auto entry = claimed.find(edge.to);
            if (entry == claimed.end() || !entry->second[edge.to_node_type].testBit(edge.to_node))
                continue;
            if (std::ranges::none_of(shared_detours, [&](auto detour)
                {
                    return detour.size() > i - prefix && samePhysicalFragment(edge, detour[i - prefix]);
                }))
                return false;
        }
        return true;
    };
    // Permit only identical directed edges of detours already proved for the very same cut.
    // Called at each Landing and JUMP before continuing the forward search.
    // Each fragment has its own parent, so node masks alone cannot establish identity.
    RouteSearchBudget::NodeProbeTimer timer;
    const auto stopped = [&]
    {
        return !budget.states_left || timer.expired(&budget) || cancelled();
    };
    // Keep one timer and counter across every STEP, Crossbar and physical continuation.
    // Called by the reverse check, searchLocalEndpoint(), searchReplacementPath() and iterativeFastSearch().
    auto &device = fpga::Device::current();
    const auto *first_tile = device.getTile(first.tile.x, first.tile.y);
    const bool use_jump_span = device.reverse_topology_ready && device.jumps_stay_on_routing_tiles &&
        first_tile && device.routeTile(*first_tile) == first_tile;
    // Without verified routing-Tile spans, allow any displacement in one JUMP.
    constexpr int unlimited = std::numeric_limits<int>::max();
    const JumpDistance distances{last.tile, use_jump_span ? device.maximum_jump_span
                                                         : Coord{unlimited, unlimited}};
    const size_t minimum_hops = distances.minDistance(first.tile);
    if (minimum_hops == std::numeric_limits<size_t>::max() || minimum_hops > max_depth)
        return false;

    const auto finish = device.getTile(last.tile.x, last.tile.y);
    if (!finish || !finish->cb_type)
        return false;
    const auto terminal_reservations = last.type == CB_NODE_LOCAL
        ? fpga::packedInputJointReservations(*finish, binding.to, binding.to_port) : NodeMask{};
    struct ActiveTile
    {
        RouteNodeMasks nodes;
        NodeMask transit_joints;
        NodeMask transit_locals;
        unsigned visits = 0;
    };
    // Record failed continuations only for this origin, lease projection and overshoot.
    absl::flat_hash_map<std::pair<const Tile *, int>, size_t> failed_depth;
    size_t path_dependencies = 0;
    const bool has_tail_visits = !retained_visits.empty();
    const Tile *last_retained_tile = nullptr;
    if (!countReplacementTileVisits(path, last_retained_tile, retained_visits))
        return false;
    // The first recursive frame counts the prefix's last entrance when the route continues there.
    if (last_retained_tile && last_retained_tile->coord == first.tile)
        --retained_visits[last_retained_tile];

    std::map<const Tile *, ActiveTile> active;
    const auto occupied = [&](Tile &tile, CBNodeNameType type)
    {
        NodeMask mask = fpga::congestionNodeMask(tile.cb, type);
        if (type == CB_NODE_LOCAL)
            mask |= tile.pin_state.leased_nodes;
        if (const auto entry = released.find(tile.coord); entry != released.end())
            mask &= ~entry->second[type];
        if (const auto entry = reserved.find(tile.coord); entry != reserved.end())
            mask |= entry->second[type];
        return mask;
    };
    // Read the occupancy that would remain after admitting the complete requester and its replacements.
    // Called for each departure, arrival, and terminal node during searchReplacementPath().

    const auto node_occupied = [&](const Tile &tile, CBNodeNameType type, int node)
    {
        if (const auto claimed = reserved.find(tile.coord);
            claimed != reserved.end() && claimed->second[type].testBit(node))
            return true;
        if (const auto freed = released.find(tile.coord);
            freed != released.end() && freed->second[type].testBit(node))
            return false;
        if (type == CB_NODE_DST)
            return tile.cb.dst_busy.nodes.testBit(node);
        return fpga::congestionNodeMask(tile.cb, type).testBit(node) ||
               (type == CB_NODE_LOCAL && tile.isPinNodeLeased(node));
    };
    // Check a single typed node under the requester and victim leases.
    // Called by find_arrivals(), check_incoming() and can_follow_jump().

    const auto stop_transit = [&]
    {
        if (diagnostic_work)
            ++diagnostic_work->transit_checks;
        return stopped();
    };
    // Poll deadlines inside long Crossbar walks without rereading the clock on every arc.
    // Called by visitForwardTransit() and the direct and bridged JUMP scans in searchReplacementPath().

    // This projection is fixed for one suffix. Active path leases can remove
    // options from it, so the recursive trace still checks the chosen route.
    NodeMask final_arrivals;
    absl::flat_hash_set<const Tile *> final_departures;
    size_t landing_depth = 0;
    bool arrivals_known = false;
    const auto find_arrivals = [&]
    {
        if (arrivals_known)
            return;
        arrivals_known = true;
        if (last.type == CB_NODE_DST)
        {
            final_arrivals.setBit(last.node);
            return;
        }
        const auto &reverse = finish->cb_type->backward_masks;
        if (reverse && finish->cb_type->derived_masks_valid &&
            reverse->local_joints.get(last.node).nodes == NodeMask{} &&
            reverse->local_locals.get(last.node).nodes == NodeMask{})
        {
            final_arrivals = reverse->local_dsts.get(last.node).nodes & ~occupied(*finish, CB_NODE_DST);
            return;
        }
        const auto locals = occupied(*finish, CB_NODE_LOCAL);
        const auto joints = occupied(*finish, CB_NODE_JOINT) | terminal_reservations;
        const auto available = [&](const LocalSearchNode &node)
        {
            if (stop_transit())
                return false;
            if (node.type == CB_NODE_DST)
                return !node_occupied(*finish, CB_NODE_DST, node.node);
            return (node.type == CB_NODE_LOCAL && !locals.testBit(node.node)) ||
                   (node.type == CB_NODE_JOINT && !joints.testBit(node.node));
        };
        // Test the projected leases before searching for a replacement Landing.
        // Called by searchLocalEndpoint() for each predecessor of the destination pin.
        searchLocalEndpoint(*finish, last.node, LocalSearchDirection::input, {CB_NODE_DST, -1},
            available, [&](const LocalNodePath &path)
            {
                if (final_arrivals == NodeMask{})
                    landing_depth = path.size - 2;
                final_arrivals.setBit(path.node.node);
                return SearchStep::stop;
            }, {});
    };
    // The first free DST in depth order gives a lower bound for every off-Tile prefix.
    // Called by searchReplacementPath(), can_follow_jump() and can_finish().
    if (first.tile != last.tile && last.type == CB_NODE_LOCAL)
    {
        find_arrivals();
        if (final_arrivals == NodeMask{})
            return false;
        if (minimum_hops + landing_depth > max_depth)
            return false;
    }

    const bool inverse_available = use_jump_span && device.routingTileNeighbors(*finish).has_value();
    BackwardResolveIndex index;
    index.device = &device;
    bool departures_known = false;
    const auto find_departures = [&]
    {
        if (departures_known)
            return;
        departures_known = true;
        find_arrivals();
        visitDestinationsByAngle(*finish->cb_type, nullptr, first.tile - last.tile, final_arrivals, [&](int dst)
        {
            return visitIncomingJumpsByAngle(TraceRouteBackward::incomingJumps(index, *finish, dst),
                first.tile - last.tile, [&](const BackwardResolveSource &source, CrossbarTransit)
                {
                    if (!node_occupied(*source.tile, CB_NODE_SRC, source.src))
                        final_departures.insert(source.tile);
                    return false;
                }, stop_transit);
        }, stop_transit);
    };
    // Collect the possible final SRC Tiles once under the proposed leases.
    // Called by searchReplacementPath() before a deep trace and by can_finish() near the target.
    // Each arrival can have several predecessors on different Tiles with independent leases.
    if (inverse_available && first.tile != last.tile && max_depth > quick_replacement_depth)
    {
        find_departures();
        if (final_departures.empty())
            return false;
    }

    using ReverseNode = std::tuple<const Tile *, CBNodeNameType, int>;
    absl::flat_hash_map<ReverseNode, size_t> remaining_hops;
    size_t covered_hops = 0;
    constexpr size_t bound_states = 256;
    const auto check_incoming = [&](bool measure_depth)
    {
        // An incomplete reverse check can only defer to the forward search.
        constexpr size_t component_limit = 64;
        constexpr size_t bound_radius = 4;
        const auto before = budget.states_left;
        remaining_hops.clear();
        const auto reverse = [&](const auto &self, Tile &tile, CBNodeNameType type, int id, size_t hops) -> bool
        {
            const auto enter = [&](CBNodeNameType kind, int value)
            {
                const ReplacementEndpoint point{tile.coord, kind, value};
                if (stop_transit() || !routeSearchHasStackRoom() || (!measure_depth && point == first) ||
                    before - budget.states_left >= bound_states)
                    return SearchStep::done;
                if (value < 0 || value >= CB_MAX_NODES ||
                    (point != first && point != last && node_occupied(tile, kind, value)))
                    return SearchStep::stop;
                auto [pos, fresh] = remaining_hops.try_emplace(ReverseNode{&tile, kind, value}, hops);
                if (!fresh && (!measure_depth || pos->second <= hops))
                    return SearchStep::stop;
                pos->second = hops;
                if (!measure_depth && remaining_hops.size() >= component_limit)
                    return SearchStep::done;
                if (measure_depth && kind == CB_NODE_SRC)
                {
                    if (!budget.consumeState())
                        return SearchStep::done;
                    countRouteSearchExpansion(RouteSearchEngine::preemption_replacement);
                }
                return SearchStep::expand;
            };
            // A shorter approach to a previously reached node improves its lower bound.
            // Called by traverseLocalNodes() for the projected incoming component.
            return traverseLocalNodes(*tile.cb_type, LocalSearchDirection::input, type, id, enter,
                [&](CBNodeNameType kind, int value)
                {
                    return kind == CB_NODE_DST && (!measure_depth || hops < bound_radius) &&
                        visitIncomingJumpsByAngle(TraceRouteBackward::incomingJumps(index, tile, value),
                            first.tile - tile.coord, [&](const BackwardResolveSource &source, CrossbarTransit)
                            {
                                return self(self, *source.tile, CB_NODE_SRC, source.src, hops + 1);
                            }, stop_transit);
                });
        };
        // Follow incoming JUMPs while the local predecessor search stays on the stack.
        // Called by check_incoming() and recursively from visitIncomingJumpsByAngle().
        const bool interrupted = reverse(reverse, *finish, last.type, last.node, 0);
        if (diagnostic_work)
            diagnostic_work->reverse_nodes += remaining_hops.size();
        if (measure_depth && !interrupted && !stopped())
            covered_hops = bound_radius;
        return interrupted;
    };
    // Prove disconnection or compute short JUMP bounds, always under the active forward root.
    // Called by searchReplacementPath() at entry and by can_follow_jump() on expensive STEP passes.
    if (inverse_available && first.tile != last.tile && max_depth >= short_replacement_depth &&
        !check_incoming(false))
    {
        if (diagnostic_work)
            diagnostic_work->disconnected_target = true;
        if (budget.consumeState())
            countRouteSearchExpansion(RouteSearchEngine::preemption_replacement);
        return false;
    }

    bool measured = false;
    const auto can_finish = [&](const Tile &from, const fpga::RoutingTileNeighbors &neighbors, size_t remaining)
    {
        find_departures();
        if (final_departures.contains(&from))
            return true;
        return remaining == 2 && std::ranges::any_of(neighbors.jumps, [&](const Tile *via)
        {
            return final_departures.contains(via);
        });
    };
    // Check whether one or two JUMPs can reach a usable arrival under the projected leases.
    // Called by can_follow_jump() only with complete reverse topology.
    // Each arrival has distinct incoming offsets and each departure has its own SRC lease.

    const auto trace = [&](const auto &next, ReplacementEndpoint at, size_t depth,
                           bool &cutoff) -> bool
    {
        if (stopped())
            return false;
        const size_t min_remaining_jumps = distances.minDistance(at.tile);
        if (min_remaining_jumps > depth || (at.tile != last.tile && landing_depth > depth - min_remaining_jumps))
        {
            cutoff |= min_remaining_jumps != std::numeric_limits<size_t>::max();
            return false;
        }
        if (!budget.consumeState())
            return false;
        countRouteSearchExpansion(RouteSearchEngine::preemption_replacement);
        if (at == last && !has_tail_visits)
        {
            ++path_dependencies;
            return combinatorialRouteVisitsValid(path);
        }
        auto *tile = device.getTile(at.tile.x, at.tile.y);
        if (!tile || !tile->cb_type || at.node < 0)
            return false;
        auto [entry, inserted] = active.try_emplace(tile);
        auto &visit = entry->second;
        if (inserted)
        {
            // The projected leases are immutable for this root. Keep the transit masks
            // separate because the destination can use its own packed input reservation.
            visit.transit_joints = occupied(*tile, CB_NODE_JOINT) | fpga::packedInputJointReservations(*tile);
            visit.transit_locals = occupied(*tile, CB_NODE_LOCAL);
            for (const auto &reservation : tile->input_local_reservations)
                visit.transit_locals.setBit(reservation.first);
        }
        if (visit.visits != 0 || at == last)
            ++path_dependencies;
        const auto retained = retained_visits.find(tile);
        const unsigned prior_visits = retained != retained_visits.end() ? retained->second : 0;
        const bool can_enter = prior_visits + visit.visits < RouteTileVisit::limit;
        if (at == last)
            return (can_enter || (!path.empty() && path.back().from == at.tile)) &&
                   combinatorialRouteVisitsValid(path);
        if (!can_enter || visit.nodes[at.type].testBit(at.node))
            return false;
        ++visit.visits;
        visit.nodes[at.type].setBit(at.node);
        const auto release_visit = on_return([&]
        {
            visit.nodes[at.type].clearBit(at.node);
            --visit.visits;
        });

        if (tile == finish && last.type == CB_NODE_LOCAL)
        {
            const auto locals = occupied(*tile, CB_NODE_LOCAL) | visit.nodes[CB_NODE_LOCAL];
            const auto blocked_joints = occupied(*tile, CB_NODE_JOINT) | visit.nodes[CB_NODE_JOINT] | terminal_reservations;
            const auto available = [&](const LocalSearchNode &node)
            {
                if (diagnostic_work)
                    ++diagnostic_work->landing_arcs;
                if (stopped())
                    return false;
                if (node.type == at.type && node.node == at.node)
                    return true;
                return (node.type == CB_NODE_LOCAL && !locals.testBit(node.node)) ||
                       (node.type == CB_NODE_JOINT && !blocked_joints.testBit(node.node));
            };
            // Use the projected leases, allowing the arrival already held by this frame.
            // Called by searchLocalEndpoint() in the replacement trace at the sink.
            const auto landing = [&](const LocalNodePath &arc)
            {
                for (auto *part = &arc; part->parent; part = part->parent)
                    path.push_back(replacementEdge({tile->coord, part->node.type, part->node.node},
                        {tile->coord, part->parent->node.type, part->parent->node.node}));
                return SearchStep::done;
            };
            // Emit the Landing edges in signal order at the exact arrival.
            // Called by searchLocalEndpoint() in the replacement trace at the sink.
            // Each parent contributes a separate edge to the replacement route.
            const auto size = path.size();
            if (searchLocalEndpoint(*tile, last.node, LocalSearchDirection::input, {at.type, at.node},
                            available, landing, {depth, &cutoff}))
            {
                if (shares_prefix(size) && combinatorialRouteVisitsValid(path))
                    return true;
                ++path_dependencies;
            }
            path.resize(size);
        }
        if (stopped())
            return false;
        if (depth == 0)
        {
            cutoff = true;
            return false;
        }
        auto sources = occupied(*tile, CB_NODE_SRC) | visit.nodes[CB_NODE_SRC];
        const auto joints = visit.transit_joints | visit.nodes[CB_NODE_JOINT];
        const auto locals = visit.transit_locals | visit.nodes[CB_NODE_LOCAL];
        const auto can_follow_jump = [&](Tile &destination, ReplacementEndpoint arrived, size_t available_depth)
        {
            if ((arrived != last && node_occupied(destination, CB_NODE_DST, arrived.node)) ||
                overshoot.rejects(first.tile, at.tile, arrived.tile, last.tile))
                return false;
            const size_t min_remaining_jumps = distances.minDistance(arrived.tile);
            if (min_remaining_jumps >= available_depth || landing_depth >= available_depth - min_remaining_jumps)
            {
                cutoff |= min_remaining_jumps != std::numeric_limits<size_t>::max();
                return false;
            }
            const auto jump_depth = available_depth - landing_depth;
            // Small replacement searches also need the four-JUMP bound. Spend at
            // most a quarter of the remaining states measuring it, once per root.
            if (!measured && inverse_available && failed_depth.size() >= 256 &&
                budget.states_left >= 4 * bound_states)
            {
                measured = true;
                check_incoming(true);
            }
            if (covered_hops && jump_depth <= covered_hops + 1)
            {
                const auto bound = remaining_hops.find({&destination, CB_NODE_DST, arrived.node});
                if (bound == remaining_hops.end() || bound->second >= jump_depth)
                {
                    cutoff = true;
                    return false;
                }
            }
            if (jump_depth == 1 && &destination == finish)
            {
                find_arrivals();
                if (!final_arrivals.testBit(arrived.node))
                {
                    cutoff = true;
                    return false;
                }
            }
            if (inverse_available && (jump_depth == 2 || jump_depth == 3) && &destination != finish)
            {
                const auto neighbors = device.routingTileNeighbors(destination);
                if (neighbors && !can_finish(destination, *neighbors, jump_depth - 1))
                {
                    // Only a Tile with an available exit can benefit from a deeper pass.
                    if (destination.cb_type && !neighbors->jumps.empty())
                    {
                        destination.cb_type->ensureDerivedMasks();
                        cutoff |= (destination.cb_type->valid_src_nodes & ~occupied(destination, CB_NODE_SRC)) != NodeMask{};
                    }
                    return false;
                }
            }
            const auto failed = failed_depth.find({&destination, arrived.node});
            if (failed == failed_depth.end() || failed->second < available_depth - 1)
                return true;
            cutoff |= failed->second != std::numeric_limits<size_t>::max();
            return false;
        };
        // Check leases and depth, including adjacency for the last two JUMPs.
        // Called before finding an internal bridge and before appending a physical JUMP.
        const auto allow_bridged_exit = [&](int src)
        {
            if (visitForwardJumpTargets(device, *tile, src, [&](const TileJumpTarget &target)
            {
                return can_follow_jump(*target.tile, {target.tile->coord, CB_NODE_DST, target.dst_node}, depth - 1);
            }, stop_transit))
                return true;
            if (diagnostic_work)
                ++diagnostic_work->skipped_bridged_exits;
            return false;
        };
        // Search for an admissible physical destination before building any internal route to the SRC.
        // Called by visitBridgedSources() after all direct departures fail.
        // An SRC can resolve to several Tiles and each arrival has its own live leases and bounds.
        return pnr::visitForwardTransit(*tile->cb_type, last.tile - at.tile, at.type, at.node,
            locals, joints, sources, [&](int src, const CrossbarPath *bridge)
            {
                const size_t remaining = depth - 1 - (bridge ? bridge->depth : 0);
                return visitForwardJumpTargets(device, *tile, src, [&](const TileJumpTarget &target)
                {
                    if (diagnostic_work)
                        ++diagnostic_work->jump_targets;
                    const ReplacementEndpoint arrived{target.tile->coord, CB_NODE_DST, target.dst_node};
                    if (!can_follow_jump(*target.tile, arrived, remaining + 1))
                        return false;
                    const auto size = path.size();
                    ReplacementEndpoint previous = at;
                    const auto append = [&](const auto &emit, const CrossbarPath *relay) -> void
                    {
                        if (!relay)
                            return;
                        emit(emit, relay->previous);
                        const ReplacementEndpoint node{at.tile, relay->bridge.type, relay->bridge.node};
                        path.push_back(replacementEdge(previous, node));
                        previous = node;
                    };
                    // Append the intermediate Crossbar arcs in the order the signal traverses them.
                    // Called for the selected departure and recursively for its intermediate nodes.
                    append(append, bridge);
                    const ReplacementEndpoint departure{at.tile, CB_NODE_SRC, src};
                    if (previous != departure)
                        path.push_back(replacementEdge(previous, departure));
                    auto jump = replacementEdge(departure, arrived);
                    jump.route_jump = target.jump_node;
                    jump.dst_wire_name = target.dst_wire;
                    path.push_back(std::move(jump));
                    if (!shares_prefix(size))
                    {
                        path.resize(size);
                        return false;
                    }
                    for (size_t i = size; i + 1 < path.size(); ++i)
                        visit.nodes[path[i].to_node_type].setBit(path[i].to_node);
                    const size_t dependencies_before = path_dependencies;
                    bool child_cutoff = false;
                    if (next(next, arrived, remaining, child_cutoff))
                        return true;
                    cutoff |= child_cutoff;
                    // A return to an active Tile or a rejected complete path may depend on this prefix.
                    if (dependencies_before == path_dependencies && !stopped())
                        failed_depth[{target.tile, arrived.node}] = child_cutoff
                            ? remaining : std::numeric_limits<size_t>::max();
                    for (size_t i = size; i + 1 < path.size(); ++i)
                        visit.nodes[path[i].to_node_type].clearBit(path[i].to_node);
                    path.resize(size);
                    return false;
                }, stop_transit);
                // Try the replacement with the current Crossbar chain still active.
                // Called by visitForwardJumpTargets() once per resolved target.
                // Each path fragment marks a distinct node and must be undone on rejection.
            }, stop_transit, CrossbarTransit::all, allow_bridged_exit,
               {depth - 1, &cutoff});
    };
    // Charge JUMPs and intermediate LOCALs and JOINTs to the same replacement depth.
    // Called at the retained prefix and recursively for each resolved departure.
    const auto search = [&]
    {
        bool cutoff = false;
        if (first.tile == last.tile && trace(trace, first, 0, cutoff))
            return true;
        const size_t step = fastSearchStep(first.tile, last.tile);
        const size_t depth = std::min(max_depth, 10 * step);
        const size_t direct = std::max(quick_replacement_depth, minimum_hops + landing_depth);
        if (direct < std::min(step, depth))
        {
            cutoff = false;
            if (trace(trace, first, direct, cutoff))
                return true;
            if (!cutoff || stopped())
                return false;
        }
        return iterativeFastSearch(first.tile, last.tile, depth, [&](size_t limit, bool &more)
        {
            return trace(trace, first, limit, more);
        }, stopped);
    };
    // Try a local join and the shortest feasible JUMP depth before the ordinary STEP passes.
    // Called once by searchReplacementPath().
    return search();
}
// Search the projected fabric for a replacement path within the root's existing budget.
// Called by fastSearchReplacement().

bool fastSearchReplacement(ReplacementEndpoint first, ReplacementEndpoint last,
    const rtl::NetRouteBinding &binding, const RouteMasksByTile &released,
    const RouteMasksByTile &reserved, const RouteOvershoot &overshoot, std::vector<Wire> &path,
    size_t &work_left, absl::FunctionRef<bool()> cancelled, size_t max_depth,
    ReplacementProofWork *diagnostic_work, ReplacementTileVisits retained_visits,
    std::span<const std::span<const Wire>> shared_detours)
{
    const auto allowance = std::min(work_left, RouteSearchBudget::default_state_limit);
    RouteSearchBudget budget("fastSearchReplacement", allowance);
    RouteSearchBudget::enterSearch(&budget);
    const on_return charge([&]
    {
        const auto used = allowance - budget.states_left;
        work_left -= used;
        if (RouteSearchBudget::timedOut(&budget))
            std::fprintf(stderr, "REPLACEMENT_TIMEOUT owner='%s' start=(%d,%d)/%d:%d target=(%d,%d)/%d:%d "
                         "states=%zu limit=%zu\n", binding.route_name.c_str(),
                         first.tile.x, first.tile.y, int(first.type), first.node,
                         last.tile.x, last.tile.y, int(last.type), last.node, used, allowance);
    });
    // Charge every exit and identify the displaced connection even during timeout unwinding.
    // Called when fastSearchReplacement() leaves scope.
    const bool joined = allowance && searchReplacementPath(first, last, binding, released, reserved,
        overshoot, path, budget, cancelled, max_depth, diagnostic_work, std::move(retained_visits), shared_detours);
    return !RouteSearchBudget::expired(&budget) && joined;
}
// Start a replacement search with a fresh deadline and charge the caller for the states used.
// Called by replacePreemptionVictims(), proveTransitReturn(), MovedSourceTrunks::planReconnections() and checkReplacementDeadline().

} // namespace pnr
