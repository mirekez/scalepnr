#include "RouteEndpoints.h"
#include "Device.h"
#include "RouteHelpers.h"
#include "TraceRouteCommon.h"
#include "RouteSearchBudget.h"
#include "RouteTaskTiming.h"
#include "RouteTileVisit.h"
#include "Tile.h"
#include "Wire.h"
#include "RouteLanding.h"
#include "on_return.h"
#include "FastSearchTree.h"
#include "TraceRouteBackward.h"
#include "TraceRouteForward.h"
#include "RouteSearchStack.h"
#include "RouteDiagnostic.h"
#include "RoutePreemption.h"
#include "InputRepairBudget.h"
#include "EndpointNodeLease.h"
#include "RouteSource.h"

namespace pnr
{
namespace
{

using route_detail::ROUTE_POS_SOURCE;
using route_detail::ROUTE_POS_TRANSIT;
using route_detail::ROUTE_POS_FORK;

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
            if (hop->terminal_chain)
                RouteEndpoints::appendLocalEndpointEdges(*hop->terminal_chain, LocalSearchDirection::input, path);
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
                visit_ingress, target_visit.state ? 1 : 0, arrivals,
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
                const auto enter = [&](Tile &tile, CBNodeNameType type, int node, LandingLinks, size_t)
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
    const auto decision_stream = []() -> std::ostream *
    {
        return RouteCongestionTrace::current
                   ? &RouteCongestionTrace::current->stream()
                   : nullptr;
    };
    // Read the active per-net diagnostic stream even if tracing began mid-search.
    // Called by routeBackwardToTakeoff() at each logging site.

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

    if (auto *out = decision_stream())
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
        if (auto *out = decision_stream())
            *out << "PROBE_BEGIN tile=(" << source.tile->coord.x << ','
                 << source.tile->coord.y << ") src=" << source.src
                 << " depth=" << node.depth << " placement=" << use_path_probe
                 << '\n';
        bool accepted = use_path_probe && path_probe
                            ? path_probe(*source.tile, source.src, takeoff,
                                         std::ref(materialize))
                            : selected_probe(*source.tile, source.src, takeoff);
        if (auto *out = decision_stream())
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
            if (auto *out = decision_stream())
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
            if (auto *out = decision_stream())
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
        auto *out = decision_stream();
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
                RouteEndpoints::appendLocalEndpointEdges(path, LocalSearchDirection::input, internal_edges);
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

} // namespace pnr
