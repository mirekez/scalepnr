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

#include <limits>

namespace pnr
{
namespace
{

using route_detail::ROUTE_POS_SOURCE;
using route_detail::ROUTE_POS_TRANSIT;
using route_detail::ROUTE_POS_FORK;

using BackwardSource = BackwardResolveSource;

struct ReverseJoinOptions
{
    size_t max_depth = std::numeric_limits<size_t>::max();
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

    // Apply the forward trace's original corridor and per-JUMP limit to a reverse proof.
    // Called by visitTypedLandingEntries() and admit_from().
    bool respectsForwardBounds(fpga::Coord from, fpga::Coord to, fpga::Coord sink) const
    {
        return !forward_origin ||
            (!jumpOvershootsTarget(*forward_origin, from, sink) &&
             !jumpOvershootsTarget(*forward_origin, to, sink) &&
             !jumpOvershootsTarget(from, to, sink));
    }

    // Check the root state limit on every probe and sample the clock between expansions.
    // Called by expand(), reverseFastSearchToAnchor(), visitTypedLandingEntries() and visitLanding().
    bool stopped() const
    {
        return !net_budget->states_left ||
               InputRepairBudget::stopped() || probe_timer.expired(net_budget);
    }

    // Charge every ingress state. Both roots start the clock before constructing these options.
    // Called by reverseFastSearchToAnchor() and visitTypedLandingEntries().
    bool expand() const
    {
        if (stopped() || !InputRepairBudget::expand())
            return false;
        --net_budget->states_left;
        return true;
    }
};

// Count the intermediate relays of a compact Landing, excluding the DST and mapped input.
// Called by reverseFastSearchToAnchor() and routeBackwardToTakeoff().
size_t compactLandingDepth(const fpga::CBType::TerminalEntry &entry)
{
    return (entry.joint >= 0) + (entry.joint2 >= 0);
}

// Keep the compact suffix and its four possible claims alive throughout the recursive join.
// Called by reverseFastSearchToAnchor() and routeBackwardToTakeoff() after their admission checks.
bool visitCompactJoin(fpga::Tile &tile, fpga::CBState &state, int pin,
                      const fpga::CBType::TerminalEntry &entry,
                      const std::array<fpga::Wire, 2> &wires,
                      absl::FunctionRef<bool(const BackwardTerminalIngress &)> visit)
{
    const BackwardTerminalIngress ingress{&tile, entry.dst, pin, {}, {wires.begin(), wires.end()}};
    const EndpointNodeLease input{state.local_busy.nodes, pin};
    const EndpointNodeLease arrival{state.dst_busy.nodes, entry.dst};
    const EndpointNodeLease relay{state.joint_busy.nodes, entry.joint};
    const EndpointNodeLease first_relay{state.joint_busy.nodes, entry.joint2};
    return visit(ingress);
}

// Continue a selected Landing with the caller's remaining depth, timer and states.
// Called by reverseFastSearchToAnchor() and routeBackwardToTakeoff().
bool traceFromLanding(const BackwardTerminalIngress &ingress, size_t depth,
                      fpga::Coord hint, BackwardResolveIndex &index, RouteSearchBudget &budget,
                      size_t limit, bool &cutoff, BackwardTakeoffRoute &result,
                      const BackwardEndpoint &endpoint, BackwardTakeoffStateView *states = nullptr,
                      const BackwardTakeoffCancel *cancel = nullptr)
{
    RouteEndpoints endpoints;
    endpoints.search_cancel = cancel;
    TraceRouteBackward trace;
    trace.docking = &endpoints;
    trace.engine = RouteSearchEngine::backward_join;
    bool stopped = false;
    const TraceRouteBackward::BackwardPass pass{
        .index = index, .result = result, .ingress = ingress, .root_budget = &budget,
        .depth_limit = limit, .root_hop_limit = limit, .cutoff = cutoff,
        .path_states = states, .endpoint = &endpoint};
    return trace.fastBackwardSearch(TraceRouteBackward::BackwardRoute{pass, *ingress.tile, ingress.dst,
                                    {hint, stopped, budget.states_left, depth}});
}

// Distinguish an already routed DST from a temporary arrival in a completed candidate.
// Called by routeBackwardToTakeoff() and conflictsWithTakeoff() only when borrowing an occupied DST.
// Compact and typed JUMPs store the destination in different fields of each wire.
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

// Reject preemption of a node temporarily leased by the candidate itself.
// Called by reverseFastSearchToAnchor() when reporting a complete occupied Takeoff.
// Validate the emitted wires only at a proposed cut, keeping each search step a mask check.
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

// Build the numeric hop needed to walk a backward RouteEndpoints path.
// Called by reverseFastSearchToAnchor() and routeBackwardToTakeoff().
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

// Walk live typed arcs to a Landing entry or an exact mapped anchor in the sink Crossbar.
// Called by reverseFastSearchToAnchor() and routeBackwardToTakeoff().
bool visitTypedLandingEntries(fpga::Tile &tile, int pin,
                                const ReverseJoinOptions &options,
                                absl::FunctionRef<bool(const BackwardTerminalIngress &, size_t)> visit,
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
            BackwardTerminalIngress arrival{node.tile, node.node, pin};
            RouteEndpoints::appendLocalEndpointEdges(path, LocalSearchDirection::input, arrival.suffix);
            arrival.suffix.push_back(endpoint);
            return withEndpointPathLeases(*first, [&] { return visit(arrival, path.size - 2); })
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
    // Check the live occupancy of relays and leave the DST lease to the ingress callback.
    // Called by visitLocalPath() for each typed Landing predecessor.
    const auto available = [&](const LocalNodePath &path, const LocalSearchNode &node)
    {
        auto &owner = *node.tile;
        if (!options.respectsForwardBounds(owner.coord, path.node.tile->coord, tile.coord))
            return false;
        options.inspect(owner.coord);
        if (node.type == CB_NODE_DST)
            return true;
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
    LocalPathSearch search{
        .enter = enter,
        .available = available,
        .exhausted = [](const LocalNodePath &) {},
        .count_root = false,
        .stopped = stopped,
        .check_joint_deadends = exact_arrivals == nullptr,
        .interrupted = options.departure_check ? &options.departure_check->interrupted : nullptr};
    if (depth.remaining != std::numeric_limits<size_t>::max())
    {
        // The walk counts the final DST edge. Only intermediate relays consume STEP.
        search.depth = {depth.remaining + 1, depth.cutoff};
        search.minimum_remaining.emplace(+[](const LocalSearchNode &node) -> size_t
        {
            return node.type != CB_NODE_DST;
        });
    }
    const LocalNodePath root{{&tile, CB_NODE_LOCAL, pin}, nullptr};
    if (!options.prebuilt_backward_index)
        return localBackwardSearch(LocalPinWalk{search, root});
    return followDedicatedInputs(*options.prebuilt_backward_index, exact_arrivals ? 0 : options.radius,
                              search, root, &options.reserved_terminal_joints, unleased_target_visits);
}

// Prove Landing to a forward anchor through compact and general paths at the caller's depth.
// Called by visitLanding().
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
                                   hasFreeDstDepartureSrc(anchor_tile, anchor_node, blockedTransitLocals(anchor_tile));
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
    const fpga::Tile *preferred_tile = nullptr;
    int preferred_dst = -1;
    // Keep a diagnostic copy only when the caller requested individual decisions.
    // Called by the Landing callbacks at an accepted endpoint or a rejection.
    const auto remember = [&](const BackwardArrival &node, const char *reason)
    {
        if (options.trace_backward_attempts)
            result.backward_attempts.push_back({node.ingress.dst, reason, node.suffix()});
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

    const auto finish = [&](const BackwardArrival &node, std::vector<fpga::Wire> path, bool blocked_terminal,
                            const BlockedTakeoff *blocker = nullptr)
    {
        markGraphArrivals(path);
        if (!combinatorialRouteVisitsValid(path))
            return false;
        if (options.trace_backward_attempts)
            result.backward_attempts.push_back({node.ingress.dst, "meet", path});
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

    // Keep reverse Landing JUMPs inside the sink window or within the anchor's overshoot allowance.
    // Called by fastBackwardSearch() and the occupied Takeoff check.
    const auto admit_from = [&](const BackwardArrival &node,
                                const BackwardSource &source)
    {
        if (!source.tile || !source.tile->cb_type)
            return false;
        if (index.device && !index.allow_external_sources &&
            !withinSearchWindow(source.tile->coord, index.center, index.radius))
            return false;
        if (!options.respectsForwardBounds(source.tile->coord, node.tile->coord, target_tile.coord))
            return false;
        // Check crossings and continued outward movement on one axis.
        // Called by admit_from() for both coordinates of the reverse JUMP.
        const auto overshoots_axis = [](int from, int to, int anchor)
        {
            constexpr int allowance = fpga::ROUTE_DIRECTION_SWITCH_DISTANCE;
            if (to - anchor > allowance)
                return from <= anchor || to > from;
            if (anchor - to > allowance)
                return from >= anchor || to < from;
            return false;
        };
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

    size_t hop_limit = 0;
    bool depth_cutoff = false;
    // Check the exact anchor against one incoming JUMP selected by the backward tracer.
    // Called by trace_entry() and compact_entry() for free or occupied Takeoff proofs.
    const auto try_anchor = [&](const BackwardArrival &node, const BackwardSource &source,
                                bool blocked_terminal, bool busy_anchor = false)
    {
        const bool may_preempt = options.allow_takeoff_preemption && !blocked_terminal;
        if (source.tile != &anchor_tile ||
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
            const int local = findLandingLocalRelay(anchor_tile, anchor_node, source.src, blockedTransitLocals(anchor_tile));
            if (local < 0 || !LocalSearchDepth{hop_limit, &depth_cutoff}.allows(node.depth + 2))
                return false;
            const LocalSearchNode relay{&anchor_tile, fpga::CB_NODE_LOCAL, local};
            const LocalSearchNode departure{&anchor_tile, fpga::CB_NODE_SRC, source.src};
            const std::array internal{
                typedEndpointEdge({&anchor_tile, anchor_type, anchor_node}, relay),
                typedEndpointEdge(relay, departure)};
            auto jump = typedEndpointEdge(departure, {node.tile, fpga::CB_NODE_DST, node.dst});
            jump.route_jump = source.route_jump;
            jump.dst_wire_name = dstName(*node.tile, node.dst);
            auto path = node.suffix();
            path.insert(path.begin(), jump);
            path.insert(path.begin(), internal.begin(), internal.end());
            return finish(node, std::move(path), blocked_terminal);
        }
        const int next_depth = node.depth + 1 + (joint >= 0) + (joint2 >= 0);
        if (!LocalSearchDepth{hop_limit, &depth_cutoff}.allows(next_depth))
            return false;
        auto edge = TraceRouteBackward::EdgeBuilder{*node.tile, node.dst, source}(
            anchor_node, joint, joint2, options.source_local);
        edge.from_wire_name = anchor_wire;
        const bool free = !busy_anchor && canUsePhysicalJump(anchor_tile.cb, anchor_node,
                                                              source.src, joint, joint2, true);
        if (!free && !may_preempt)
            return false;
        auto path = node.suffix();
        path.insert(path.begin(), edge);
        if (free)
            return finish(node, std::move(path), blocked_terminal);
        const auto cut = blockedTakeoffFromEdge(edge, anchor_tile.cb, true);
        return finish(node, std::move(path), false, &cut);
    };

    BackwardTakeoffRoute traced;
    // Hand a leased compact or typed Landing to the main recursive backward trace.
    // Called by compact_entry() and visit_free_entries().
    const auto trace_entry = [&](const BackwardTerminalIngress &ingress, size_t depth,
                                 bool blocked_terminal)
    {
        // Record the terminal DST and accept an exact same-Tile arrival.
        // Called at each DST by TraceRouteBackward::fastBackwardSearch().
        const auto enter = [&](const BackwardArrival &node)
        {
            if (node.reverse_edges.empty())
            {
                const auto recent = recentSearchEntries(result.backward_frontier);
                if (std::none_of(recent.begin(), recent.end(), [&](const auto &item)
                    { return item.coord == node.tile->coord && item.dst == node.dst; }))
                    result.backward_frontier.push_back({node.tile->coord, node.dst, int(node.depth)});
                if (!options.source_local && node.tile == &anchor_tile && node.dst == anchor_node &&
                    finish(node, node.suffix(), blocked_terminal))
                    return SearchStep::done;
            }
            if (node.depth == hop_limit)
                remember(node, "depth_limit");
            return SearchStep::expand;
        };
        const auto probe = [&](const BackwardArrival &node, const BackwardSource &source)
        {
            return try_anchor(node, source, blocked_terminal);
        };
        // An occupied transit DST can only provide evidence for preemption at the first JUMP.
        // Called by TraceRouteBackward::fastBackwardSearch() with the proposed edge on the stack.
        const auto predecessor = [&](const BackwardArrival &node, bool occupied)
        {
            if (!options.source_local && node.tile == &anchor_tile && node.dst == anchor_node)
                return SearchStep::stop;
            if (occupied)
            {
                ++result.backward_busy_reject_count;
                remember(node, "busy_transit");
                if (options.allow_takeoff_preemption && !blocked_terminal && node.depth < hop_limit)
                {
                    const auto check = [&](const BackwardSource &source, CrossbarTransit)
                    {
                        return admit_from(node, source) && try_anchor(node, source, false, true);
                    };
                    TraceRouteBackward{}.fastBackwardSearch(TraceRouteBackward::IncomingJumps{
                        index, *node.tile, node.dst, anchor_tile.coord - node.tile->coord, check, [&] { return options.stopped(); }});
                }
                return SearchStep::stop;
            }
            if (node.depth == hop_limit)
            {
                depth_cutoff = true;
                return SearchStep::stop;
            }
            ++result.backward_push_count;
            return SearchStep::expand;
        };
        const BackwardEndpoint endpoint{enter, admit_from, probe, predecessor, &anchor_tile,
                                        preferred_tile, preferred_dst};
        return traceFromLanding(ingress, depth, anchor_tile.coord, index, *options.net_budget,
                                hop_limit, depth_cutoff, traced, endpoint);
    };

    // Count a reached DST once and start the reverse trace only if its required JUMP fits.
    // Called by visit_compact_entries() for free and occupied arrivals.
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
        const size_t landing_depth = compactLandingDepth(entry);
        if (!LocalSearchDepth{hop_limit, &depth_cutoff}.allows(landing_depth))
            return false;
        // Count the reached DST here only when no depth remains for its JUMP.
        // Otherwise fastBackwardSearch counts it.
        if (!same_anchor && landing_depth == hop_limit)
        {
            depth_cutoff = true;
            if (options.expand())
                countRouteSearchExpansion(RouteSearchEngine::backward_join);
            return options.stopped();
        }
        const auto wires = terminalWires(target_tile, pin, entry);
        // Preserve occupied-entry evidence separately from a successful free join.
        // Called by visitCompactJoin() with all temporary terminal claims installed.
        const auto join = [&](const BackwardTerminalIngress &root)
        {
            if (busy_dst && !busy_joint && options.allow_takeoff_preemption)
            {
                const std::vector<fpga::Wire> empty;
                const BackwardArrival arrival_node{&target_tile, entry.dst, size_t(landing_depth), empty, root};
                const auto check = [&](const BackwardSource &source, CrossbarTransit)
                {
                    return admit_from(arrival_node, source) && try_anchor(arrival_node, source, false, true);
                };
                TraceRouteBackward{}.fastBackwardSearch(TraceRouteBackward::IncomingJumps{
                    index, target_tile, entry.dst, anchor_tile.coord - target_tile.coord, check, [&] { return options.stopped(); }});
            }
            if (!occupied_pass || !result.blocked_terminal_reachable)
                trace_entry(root, landing_depth, occupied_pass);
            return result.success || options.stopped();
        };
        return visitCompactJoin(target_tile, target_tile.cb, pin, entry, wires, join);
    };

    // Keep compact relays for mapped outputs and the held sink DST; defer them for other DST approaches.
    // Called by visit_free_entries() and by the reverse root for occupied entries.
    const auto visit_compact_entries = [&](bool occupied, const NodeMask *arrivals = nullptr,
                                           bool relays_only = false)
    {
        return visitSearchNodes(*target_tile.cb_type, fpga::CB_NODE_LOCAL, pin_nodes, [&](int pin)
        {
            if (target_tile.isPinNodeLeased(pin) || target_tile.cb.local_busy.nodes.testBit(pin))
                return false;
            return visitLandingEntriesByAngle(target_tile, pin, anchor_tile.coord, index.incomingDirections(target_tile),
                [&](int dst) { return !arrivals || arrivals->testBit(dst); },
                [&](const auto &entry)
                {
                    if (arrivals)
                    {
                        const bool held_dst = !options.source_local && &anchor_tile == &target_tile &&
                                              entry.dst == anchor_node;
                        const bool deferred = !options.source_local && !held_dst &&
                                              compactLandingDepth(entry) != 0;
                        if (deferred != relays_only)
                            return false;
                    }
                    return compact_entry(pin, entry, occupied);
                },
                [&] { return options.stopped() || result.success; });
        });
    };

    // Preserve individual local edges for known arrivals with relays.
    // Called by visit_free_entries() after the initial compact scan.
    const auto visit_general_entries = [&](const NodeMask *arrivals)
    {
        if (!(can_depart_by_src || can_ground_through_locals))
            return;
        visitSearchNodes(*target_tile.cb_type, fpga::CB_NODE_LOCAL, pin_nodes, [&](int pin)
        {
            if (target_tile.isPinNodeLeased(pin) || target_tile.cb.local_busy.nodes.testBit(pin))
                return false;
            const auto visit_ingress = [&](const BackwardTerminalIngress &root, size_t depth)
            {
                if (root.tile->cb.dst_busy.nodes.testBit(root.dst) &&
                    (options.source_local || root.tile != &anchor_tile || root.dst != anchor_node))
                    return false;
                const EndpointNodeLease arrival{root.tile->cb.dst_busy.nodes, root.dst};
                return trace_entry(root, depth, false);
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

    // Try general paths before deferred compact relays when tracing from a DST anchor.
    // Called by the reverse root for known arrivals and for the unrestricted free pass.
    const auto visit_free_entries = [&](const NodeMask *arrivals = nullptr)
    {
        visit_compact_entries(false, arrivals);
        if (result.success || options.stopped() || (options.compact_pass && !arrivals))
            return;
        visit_general_entries(arrivals);
        if (arrivals && !result.success && !options.stopped())
            visit_compact_entries(false, arrivals, true);
    };

    // Probe nearby arrivals with the ordinary forward trace. A physical arrival
    // lets Landing recheck learned JOINT marks against the current leases.
    NodeMask exact;
    if (!options.source_local && &anchor_tile == &target_tile)
        exact.setBit(anchor_node);
    // Identify physical arrivals using the same depth allowance as reverse Landing.
    const auto exact_arrivals = [&]
    {
        const size_t depth = hop_limit;
        auto &budget = *options.net_budget;
        RouteEndpoints endpoints;
        TraceRouteForward forward;
        forward.docking = &endpoints;
        forward.join_tile = &target_tile;
        forward.engine = RouteSearchEngine::forward_join;
        forward.max_expansions = budget.states_left;
        forward.max_hops = depth;
        size_t states_entered = 0;
        bool cutoff = false;
        TraceRouteForward::ReentryCounts reentries;
        absl::flat_hash_map<fpga::Tile *, NodeMask> last_departures;
        const auto *directions = index.incomingDirections(target_tile);
        // A free direct Landing can be checked immediately by the backward trace.
        // Called by fastForwardSearch() before a JUMP enters the next Tile.
        const auto accept = [&](fpga::Tile &tile, int dst, size_t used)
        {
            options.inspect(tile.coord);
            if (&tile == &target_tile)
            {
                exact.setBit(dst);
                const auto &pins = tile.cb_type->dst_local.get(dst).nodes;
                return (pins & pin_nodes & ~tile.cb.local_busy.nodes) != NodeMask{}
                    ? SearchStep::done : SearchStep::stop;
            }
            if (used >= depth)
                return SearchStep::stop;
            if (used + 1 == depth)
            {
                if (directions)
                {
                    const auto offset = tile.coord - target_tile.coord;
                    const auto &arrivals = directions->get(fpga::CBType::hopDirectionIndex(offset)).nodes;
                    if ((arrivals & ~target_tile.cb.dst_busy.nodes) == NodeMask{})
                        return SearchStep::stop;
                }
                auto &checked = last_departures[&tile];
                if (checked.testBit(dst))
                    return SearchStep::stop;
                checked.setBit(dst);
            }
            return SearchStep::expand;
        };
        const TraceRouteForward::ArrivalFilter filter = accept;
        const TraceRouteForward::ForwardPass pass{anchor_tile.coord, target_tile.coord, target_tile.coord,
            budget, depth, states_entered, reentries, nullptr, &filter};
        const auto limit = std::min(forward.max_expansions, std::max<size_t>(1, budget.states_left / 2));
        forward.fastForwardSearch(TraceRouteForward::ForwardRoute{pass, {&anchor_tile, anchor_type, anchor_node},
            {.expansion_end = limit, .cutoff = cutoff, .same_tile_depth = shared_anchor ? 2u : 1u}});
        result.forward_pop_count += forward.max_expansions - budget.states_left;
    };
    NodeMask preferred_sink;
    // Find a physically connected approach without changing any live route state.
    // Called by reverseFastSearchToAnchor() before ordinary Forward arrival discovery.
    const auto prefer_mapped_arrival = [&]
    {
        if (!options.source_local || &anchor_tile == &target_tile || !hop_limit ||
            !anchor_in_sink_window || options.stopped())
            return false;

        // Stop physical inspection when the enclosing search is cancelled or out of work.
        // Called by the mapped departure and transit visitors below.
        const auto stopped = [&] { return options.stopped(); };
        // Identify a candidate sink DST without leasing the input or accepting the route.
        // Called for direct arrivals and departures from the intermediate Tile.
        const auto reaches_pin = [&](const fpga::TileJumpTarget &arrival)
        {
            return arrival.tile == &target_tile && arrival.dst_node >= 0 &&
                !target_tile.cb.dst_busy.nodes.testBit(arrival.dst_node) &&
                (target_tile.cb_type->dst_local.get(arrival.dst_node).nodes &
                 pin_nodes & ~target_tile.cb.local_busy.nodes) != NodeMask{};
        };
        // Preserve direct arrival priority even when a two-JUMP approach is found first.
        // Called by visitTakeoff() for each mapped, directly connected free SRC.
        const auto inspect_arrival = [&](int, const fpga::TileJumpTarget &first)
        {
            if (reaches_pin(first))
            {
                preferred_tile = nullptr;
                preferred_dst = -1;
                preferred_sink = {};
                preferred_sink.setBit(first.dst_node);
                return true;
            }
            auto *middle = first.tile;
            if (hop_limit < 2 || preferred_tile || !middle || !middle->cb_type || middle == &target_tile ||
                middle == &anchor_tile || first.dst_node < 0 ||
                middle->cb.dst_busy.nodes.testBit(first.dst_node) || stopped())
                return false;

            const auto exits = middle->cb_type->dst_src.get(first.dst_node).nodes &
                               ~middle->cb.src_busy.nodes;
            visitSourcesByAngle(*middle->cb_type, target_tile.coord - middle->coord, exits,
                [&](int src)
                {
                    return visitForwardJumpTargets(fpga::Device::current(), *middle, src,
                        [&](const fpga::TileJumpTarget &last)
                        {
                            if (!reaches_pin(last))
                                return false;
                            preferred_tile = middle;
                            preferred_dst = first.dst_node;
                            preferred_sink.setBit(last.dst_node);
                            return true;
                        }, stopped);
                }, stopped);
            return false;
        };
        visitTakeoff(TakeoffDirectArrivals{anchor_tile, anchor_node,
            target_tile.coord - anchor_tile.coord, inspect_arrival, stopped});
        return !stopped() && preferred_sink != NodeMask{};
    };
    // Check the anchor itself before looking for other physical arrivals.
    hop_limit = options.max_depth;
    if (!options.stopped() && exact != NodeMask{})
        visit_free_entries(&exact);
    if (!result.success && !options.stopped() && prefer_mapped_arrival())
        visit_free_entries(&preferred_sink);
    // Do not carry the preferred approach into unrelated sink or blocker proofs.
    preferred_tile = nullptr;
    preferred_dst = -1;
    if (!result.success && !options.stopped() && hop_limit && anchor_in_sink_window)
    {
        const auto previous = exact;
        exact_arrivals();
        if (!result.success && !options.stopped() && exact != previous)
            visit_free_entries(&exact);
    }
    if (!result.success && !options.stopped())
        visit_free_entries();
    if (!result.success && !options.stopped() && !options.compact_pass)
        visit_compact_entries(true);
    result.tile_visit_reject_count += traced.tile_visit_reject_count;
    result.backward_mapping_scan_count = index.mapping_scan_count;
    result.backward_mapping_reaches_count = index.mapping_reaches_count;
    if (!result.success && options.stopped())
    {
        // A budget stop can leave a free sink entry untried.
        result.blocked_bridges.clear();
        result.blocked_terminal_reachable = false;
        result.blocked_terminal_fragments.clear();
    }

    return result;
}

} // namespace

// Ground the reached Forward node through a reverse search from the mapped input LOCAL.
// Called by visitLanding() for a LandingAnchor.
ReverseJoinResult landing_detail::proveExactLanding(const LandingTarget &target, const LandingAnchor &start,
                                                     const LandingJoinLimits &limits)
{
    const size_t max_depth = limits.max_depth < 0
        ? std::numeric_limits<size_t>::max() : static_cast<size_t>(limits.max_depth);
    auto *backward_index = limits.index;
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
    const size_t limit = limits.expansions_left ? *limits.expansions_left : RouteSearchBudget::default_state_limit;
    RouteSearchBudget budget{"fastSearchLanding", limit};
    RouteSearchBudget::enterSearch(&budget);
    const ReverseJoinOptions options{max_depth, limits.radius, limits.trace_backward_attempts,
        target.reserved_terminal_joints, backward_index, start.source_local, limits.allow_takeoff_preemption,
        &budget, limits.compact_pass, limits.forward_origin, limits.departure_check};
    auto result = reverseFastSearchToAnchor(
        start.tile, start.node, start.wire, target.tile, target.pins, options);
    result.backward_pop_count = static_cast<int>(limit - budget.states_left) - result.forward_pop_count;
    if (limits.expansions_left)
        *limits.expansions_left = budget.states_left;
    if (limits.departure_check)
        limits.departure_check->interrupted |= options.stopped();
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

// Share a free search allowance across mapped outputs with distinct physical exits.
// Called by joinFree() and joinDirect() with different physical destination requirements.
static bool traceFreeTakeoff(const TakeoffFree &request, bool direct_only)
{
    const auto &[anchor, max_hops, cancel, accept_prefix, incoming, overshoot,
                 finish_prefix, hop_cutoff, component_checked] = request;
    const auto &[driver_tile, output_locals, anchor_tile, anchor_dst, prefix, expansions_left] = anchor;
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
    trace.direct_join_only = direct_only;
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

// Allow transit before reaching the exact anchor.
// Called by visitTakeoff() for retained trunks and by joinNearby() for a free departure.
bool takeoff_detail::joinFree(const TakeoffFree &request)
{
    return traceFreeTakeoff(request, false);
}

// Prove one free JUMP from the mapped output to a distant DST.
// Called by visitTakeoff() after Backward has resolved an incoming SRC on the driver's Tile.
bool takeoff_detail::joinDirect(const TakeoffDirect &request)
{
    return traceFreeTakeoff({request.anchor, request.max_hops, request.cancel, request.accept_prefix,
                             &request.incoming, request.overshoot, request.finish_prefix,
                             request.hop_cutoff}, true);
}

// Try the requested free or occupied pass with the caller's remaining depth.
// Called by visitTakeoff() for a fixed driver near the traced anchor.
bool takeoff_detail::joinNearby(const TakeoffNearby &request)
{
    const auto &[anchor, cancel, occupied_takeoff, accept_prefix, incoming, overshoot,
                 max_hops, finish_prefix, hop_cutoff] = request;
    const auto &[driver_tile, output_locals, anchor_tile, anchor_dst, prefix, expansions_left] = anchor;
    using namespace fpga;
    if (max_hops == 0)
        return false;
    if (!occupied_takeoff)
        return joinFree({anchor, max_hops, cancel, accept_prefix, incoming, overshoot,
                         finish_prefix, hop_cutoff});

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
    // Skip first arrivals outside a closed component and leave an incomplete measurement eligible.
    // Called before previewing each occupied Takeoff.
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
                // Restrict incoming JUMPs to the fixed Takeoff corridor.
                // Called by searchBackwardComponent() before changing Tiles.
                const auto follow = [&](const LocalSearchNode &from, Coord at, CBNodeNameType before, LandingLinks &)
                {
                    const auto to = from.tile->coord;
                    if (jumpOvershootsTarget(driver_tile.coord, at, anchor_tile.coord, overshoot.tiles) ||
                        (before == CB_NODE_SRC && jumpOvershootsTarget(at, to, anchor_tile.coord, overshoot.tiles)))
                        return SearchStep::stop;
                    return SearchStep::expand;
                };
                component_closed = !searchBackwardComponent(*incoming, {&anchor_tile, CB_NODE_DST, anchor_dst},
                                                       LandingLinks::jumps, enter, follow);
            }
        }
        const auto component = reachable.find(&first);
        return !component_closed || (component != reachable.end() && component->second[CB_NODE_DST].testBit(dst));
    };
    RouteEndpoints endpoint;
    endpoint.search_cancel = cancel;
    Tile *targets[] = {&anchor_tile};
    endpoint.terminal_tiles = targets;
    if (finish_prefix)
        endpoint.commit_reached_sink = [&](std::span<const Wire> path, size_t)
        {
            return finish_prefix(path);
        };
    TraceRouteForward trace;
    trace.docking = &endpoint;
    trace.join_tile = &anchor_tile;
    trace.join_dst = anchor_dst;
    trace.overshoot = overshoot;
    trace.engine = RouteSearchEngine::forward_join;
    trace.accept_join = accept_prefix ? &accept_prefix : nullptr;
    trace.max_expansions = expansions_left;
    trace.max_hops = max_hops;
    TraceRouteForward::ReentryCounts reentries;
    size_t states_entered = 0;
    RouteSearchBudget::NodeProbeTimer timer;
    // Share the occupied Takeoff root's cancellation and work budget across outputs.
    // Called by the output scan and visitTakeoff().
    const auto stopped = [&]
    {
        return !root.available || !budget.states_left || InputRepairBudget::stopped() ||
               timer.expired(&budget) || endpoint.searchStopped();
    };
    const size_t depth = max_hops;
    bool cutoff = false;
    // Admit only the occupied first JUMP and continue in the ordinary forward recursion.
    // Called by visitSearchNodes() with the first hop's leases alive through the join.
    const auto try_output = [&](int local)
    {
        if (driver_tile.isPinNodeLeased(local))
            return false;
        const NodeMask reserved = fpga::packedInputJointReservations(driver_tile);
        return pnr::visitTakeoff(pnr::TakeoffJump{
            {&driver_tile, fpga::CB_NODE_LOCAL, local}, anchor_tile.coord,
            [&] { return stopped(); }, [&](const fpga::Wire &takeoff, fpga::Tile &target)
        {
            const size_t takeoff_depth = 1 + (takeoff.joint >= 0) + (takeoff.joint2 >= 0);
            if (!LocalSearchDepth{depth, &cutoff}.allows(takeoff_depth))
                return TakeoffDecision::skip;
            const int src = takeoff.jump;
            const bool traced_anchor = &target == &anchor_tile && takeoff.dst == anchor_dst;
            const bool busy_anchor = !traced_anchor && target.cb.dst_busy.nodes.testBit(takeoff.dst);
            auto &sources = driver_tile.cb.src_busy.nodes;
            auto &busy_joints = driver_tile.cb.joint_busy.nodes;
            if ((!traced_anchor && driver_tile.cb.src_deadend.nodes.testBit(src)) ||
                !(busy_anchor || sources.testBit(src) || busy_joints.testBit(takeoff.joint) ||
                  busy_joints.testBit(takeoff.joint2)) ||
                (!traced_anchor && !may_reach_anchor(target, takeoff.dst)) ||
                !InputRepairBudget::expand())
                return TakeoffDecision::skip;
            if (!budget.consumeState())
                return TakeoffDecision::skip;
            countRouteSearchExpansion(RouteSearchEngine::forward_join);
            if (!occupied_takeoff(takeoff, traced_anchor))
                return TakeoffDecision::skip;
            std::array first_hop{
                EndpointNodeLease{driver_tile.cb.local_busy.nodes, local},
                EndpointNodeLease{sources, src},
                EndpointNodeLease{busy_joints, takeoff.joint2},
                EndpointNodeLease{busy_joints, takeoff.joint}};
            // Suspend the occupied Takeoff's temporary bits and preserve its incumbent owners.
            // Called by TracePathLeases before attempting to commit the joined route.
            const auto release = [&]
            {
                for (auto &bit : first_hop)
                    bit.release();
            };
            // Recover the first hop only if every bit still has its prior occupancy.
            // Called by TracePathLeases after rejection. Each bit may belong to a different mask.
            const auto reacquire = [&]
            {
                if (!std::ranges::all_of(first_hop, &EndpointNodeLease::available))
                    return false;
                for (auto &bit : first_hop)
                    bit.restore();
                return true;
            };
            const TracePathLeases hop{finish_prefix ? &root : nullptr, release, reacquire};
            trace.fragments.assign(1, takeoff);
            trace.success = trace.cancelled = false;
            const TraceRouteForward::ForwardPass pass{driver_tile.coord, anchor_tile.coord,
                anchor_tile.coord, budget, depth - takeoff_depth, states_entered, reentries};
            const bool accepted = trace.fastForwardSearch(TraceRouteForward::ForwardRoute{pass, {&target, CB_NODE_DST, takeoff.dst},
                {.expansion_end = expansions_left, .cutoff = cutoff,
                 .same_tile_depth = &target == &driver_tile ? 2u : 1u,
                 .leases = finish_prefix ? &hop : nullptr}});
            return accepted && trace.success ? TakeoffDecision::accept : TakeoffDecision::skip;
        }, reserved, overshoot.tiles});
    };
    const bool joined = !stopped() && visitSearchNodes(*driver_tile.cb_type, CB_NODE_LOCAL, output_locals, try_output);
    if (hop_cutoff)
        *hop_cutoff |= cutoff;
    expansions_left = budget.states_left;
    if (!joined || RouteSearchBudget::expired(finish_prefix ? nullptr : &budget))
        return false;
    prefix.insert(prefix.end(), std::make_move_iterator(trace.fragments.begin()),
                  std::make_move_iterator(trace.fragments.end()));
    return true;
}

// Validate the input against its driver or retained route using the supplied occupancy.
// Called by endpoint_search.cpp, moving_test.cpp and source_candidate_inputs.cpp.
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


// Step backward from the input to a mapped Takeoff or a retained arrival.
// Called by routeBackwardToInput(), visitLanding(), endpoint_search.cpp, fanout_gap_replay.cpp and moving_test.cpp.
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
    // Read the active per-net diagnostic stream even if tracing began mid-search.
    // Called by routeBackwardToTakeoff() at each logging site.
    const auto decision_stream = []() -> std::ostream *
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

    // Check and lease each node in the same projected or live Crossbar.
    // Called by the Takeoff, retained anchor, transit and Landing checks below.
    const auto state = [&](fpga::Tile &tile) -> fpga::CBState &
    {
        if (state_view)
            if (auto found = state_view->find(&tile); found != state_view->end())
                return found->second;
        return tile.cb;
    };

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
    // Validate a proposed driver departure against the held suffix before returning the route.
    // Called by routeBackwardToTakeoff() for preferred and ordinary placements.
    auto accept_takeoff = [&](const BackwardResolveSource &source,
                              const BackwardArrival &node,
                              const BackwardTakeoffProbe &selected_probe,
                              bool use_path_probe = false)
    {
        std::vector<fpga::Wire> proposed;
        // Build the suffix once and refresh the first edge for each proposed output path.
        // Called by the path-aware placement probe and accept_takeoff() after acceptance.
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
        const bool accepted = use_path_probe && path_probe
            ? visitTakeoff(TakeoffPathPlacement{
                  *source.tile, source.src, takeoff, path_probe, std::ref(materialize)})
            : visitTakeoff(TakeoffPlacement{
                  *source.tile, source.src, takeoff, &selected_probe});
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
        edge.dst_wire_name = dstName(*node.tile, node.dst);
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
                                   const BackwardArrival &node)
    {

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

    // Record the deepest frontier, including incoming arcs at the STEP boundary.
    // Called by TraceRouteBackward::fastBackwardSearch().
    const auto enter = [&](const BackwardArrival &node)
    {
        if (auto *out = decision_stream())
            *out << "BACKWARD_VISIT tile=(" << node.tile->coord.x << ','
                 << node.tile->coord.y << ") dst=" << node.dst
                 << " depth=" << node.depth << '\n';
        if (int(node.depth) > result.diagnostic_depth)
        {
            result.diagnostic_depth = node.depth;
            result.diagnostic_depth_limit_reached = node.depth == depth_limit;
            result.diagnostic_previous_dsts = result.diagnostic_free_previous_dsts = result.diagnostic_children = 0;
            result.diagnostic_uses_loaded_topology = index->device != nullptr;
            const BackwardResolveKey key{node.tile->coord.x, node.tile->coord.y, node.dst};
            result.diagnostic_all_sources = resolveBackwardSources(*index, key, true).size();
            result.diagnostic_incoming_sources = result.diagnostic_window_sources =
                resolveBackwardSources(*index, key).size();
            if (!has_blocked_path)
            {
                result.failure_tile = node.tile;
                result.failure_dst = node.dst;
                result.diagnostic_fragments = node.suffix();
            }
        }
        return SearchStep::expand;
    };
    // Constrain physical sources to this trace's topology window and live lease view.
    // Called by TraceRouteBackward::fastBackwardSearch() for probes and transit.
    const auto admit = [&](const BackwardArrival &node, const BackwardSource &source)
    {
        if (!source.tile || !source.tile->cb_type ||
            state(*source.tile).src_busy.nodes.testBit(source.src))
            return false;
        if ((index->device || index->filter_indexed_sources) &&
            !withinSearchWindow(source.tile->coord, index->center, index->radius))
            return false;
        return anchors_only || !jumpOvershootsTarget(node.tile->coord, source.tile->coord, source_hint);
    };
    // Probe a mapped output before extending the route to another predecessor.
    // Called by TraceRouteBackward::fastBackwardSearch().
    const auto try_source = [&](const BackwardArrival &node, const BackwardSource &source)
    {
        if (source.tile != node.tile && !RouteTileVisit::available(source.tile))
            return false;
        ++result.incoming_edges;
        return stopped_by_caller() || visit_sources(source, node);
    };
    // Accept only the exact retained DST, sharing its lease with the prefix if necessary.
    // Called by TraceRouteBackward::fastBackwardSearch() before entering a predecessor.
    const auto predecessor = [&](const BackwardArrival &node, bool occupied)
    {
        if (anchors)
        {
            const auto found = anchors->find({node.tile, node.dst});
            if (found != anchors->end())
            {
                ++result.anchor_candidates;
                auto candidate = node.suffix();
                auto &first = candidate.front();
                if (occupied && suffixUsesDst(std::span{candidate}.subspan(1), node.tile->coord, node.dst))
                    return SearchStep::stop;
                if (first.type == fpga::Wire::WIRE_CROSSBAR)
                {
                    first.pos = occupied ? ROUTE_POS_FORK : ROUTE_POS_TRANSIT;
                    first.owns_dst = !occupied;
                }
                else
                    first.owns_from = !occupied;
                if (!combinatorialRouteVisitsValid(candidate))
                {
                    ++result.tile_visit_reject_count;
                    return SearchStep::stop;
                }
                result.source_tile = node.tile;
                result.source_src = first.jump;
                if (first.type == fpga::Wire::WIRE_ROUTE_EDGE)
                {
                    const auto jump = std::ranges::find_if(candidate, [](const fpga::Wire &wire)
                    {
                        return wire.type == fpga::Wire::WIRE_ROUTE_EDGE &&
                               wire.from_node_type == fpga::CB_NODE_SRC && wire.to_node_type == fpga::CB_NODE_DST;
                    });
                    if (jump != candidate.end())
                        result.source_src = jump->from_node;
                }
                result.anchor_id = found->second;
                result.fragments = std::move(candidate);
                result.completed_from_anchor = result.success = true;
                return SearchStep::done;
            }
        }
        ++result.diagnostic_previous_dsts;
        if (occupied)
        {
            ++result.blocked_reverse_edges;
            result.diagnostic_fragments = node.suffix();
            result.failure_tile = node.tile;
            result.failure_dst = node.dst;
            has_blocked_path = true;
            return SearchStep::stop;
        }
        ++result.diagnostic_free_previous_dsts;
        ++result.diagnostic_children;
        return SearchStep::expand;
    };
    const BackwardEndpoint endpoint{enter, admit, try_source, predecessor};
    // Continue a leased Landing with the projected or live state.
    // Called by visit_pin() for compact and typed entries.
    const auto trace_entry = [&](const BackwardTerminalIngress &ingress, size_t depth)
    {
        return traceFromLanding(ingress, depth, source_hint, *index, budget, depth_limit, depth_cutoff,
                                result, endpoint, state_view, cancel ? &cancel : nullptr);
    };

    const RouteTileVisit start{&target_tile};
    if (!start.accepted)
    {
        ++result.tile_visit_reject_count;
        return result;
    }

    result.probe_offset_used = probe_offset;
    // Trace one sink LOCAL through its compact and typed Landing entries.
    // Called by visitSearchNodes() for retained anchors and driver placement.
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
            const size_t landing_depth = compactLandingDepth(entry);
            if (!LocalSearchDepth{depth_limit, &depth_cutoff}.allows(landing_depth))
                return false;
            return visitCompactJoin(target_tile, terminal_state, pin, entry, terminal,
                [&](const BackwardTerminalIngress &root) { return trace_entry(root, landing_depth); });
        }, stopped_by_caller);
        if (compact_finished || result.success || !anchors_only || state_view || stopped_by_caller() ||
            target_tile.isPinNodeLeased(pin) || target_tile.cb.local_busy.nodes.testBit(pin))
            return compact_finished;

        // Charge the typed ingress and the physical suffix to the same allowance.
        const ReverseJoinOptions landing{.radius = 0,
            .reserved_terminal_joints = reserved_terminal_joints,
            .net_budget = &budget};
        return visitTypedLandingEntries(target_tile, pin, landing,
            [&](const BackwardTerminalIngress &arrival, size_t depth)
            {
                if (arrival.tile->cb.dst_busy.nodes.testBit(arrival.dst))
                    return false;
                const EndpointNodeLease entry{arrival.tile->cb.dst_busy.nodes, arrival.dst};
                return trace_entry(arrival, depth);
            }, 0, nullptr, {depth_limit, &depth_cutoff});
    };
    // Retained Landing uses the caller's allowance, not the placement search schedule.
    if (anchors_only)
    {
        depth_limit = max_depth > 0 ? static_cast<size_t>(max_depth)
                                    : std::numeric_limits<size_t>::max();
        if (!stopped_by_caller())
            visitSearchNodes(*target_tile.cb_type, fpga::CB_NODE_LOCAL, pin_nodes, visit_pin);
    }
    else
    {
        // Search for a driver placement under the enclosing Backward search policy.
        const auto search_depth = [&](size_t limit, bool &cutoff)
        {
            depth_limit = limit;
            depth_cutoff = false;
            const bool finished = visitSearchNodes(*target_tile.cb_type, fpga::CB_NODE_LOCAL, pin_nodes, visit_pin);
            cutoff = depth_cutoff;
            return finished || result.success;
        };
        const size_t max_hops = max_depth > 0 ? static_cast<size_t>(max_depth)
                                              : 10 * fastSearchStep(target_tile.coord, source_hint);
        iterativeFastSearch(target_tile.coord, source_hint, max_hops, search_depth, stopped_by_caller);
    }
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

// Trace backward through compact or typed Landing to a reachable retained prefix anchor.
// Called by visitLanding() for RouteAnchorOffsets.
BackwardTakeoffRoute landing_detail::matchRetainedLanding(const LandingTarget &target,
                                                           const RouteAnchorOffsets &starts,
                                                           const RetainedLandingLimits &limits)
{
    return routeBackwardToTakeoff(
        target.tile, target.pins, target.tile.coord,
        limits.max_depth, limits.radius, -1, {}, limits.index, limits.cancel, limits.max_expansions,
        0, 0, nullptr, &starts, {}, {}, target.reserved_terminal_joints);
}

} // namespace pnr
