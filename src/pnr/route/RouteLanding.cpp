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
#include "FastSearchTree.h"
#include "on_return.h"
#include "RouteDiagnostic.h"
#include "TraceRouteBackward.h"
#include "RouteSearchStack.h"
#include "InputRepairBudget.h"
#include "EndpointNodeLease.h"
#include "RoutePreemption.h"

#include <absl/container/flat_hash_set.h>

namespace pnr
{
// Hold the typed path while the endpoint callback runs.
// Called by visitTypedLandingEntries(), TraceRouteForward::visitAllFastForward() and recursively for each preceding node.
bool withEndpointPathLeases(const LocalNodePath &path,
                              absl::FunctionRef<bool()> visit)
{
    auto &mask = RouteEndpoints::terminalMask(*path.node.tile, path.node.type);
    const EndpointNodeLease lease{mask, path.node.node};
    return path.parent ? withEndpointPathLeases(*path.parent, visit) : visit();
}


using route_detail::ROUTE_POS_TRANSIT;

// Pass directly from each angle-ranked sink DST to its compact Landing paths.
// Called by visitAllFastPathsToAnchor(), visitBackwardToTakeoff() and landing_detail::visitAllLeasedIngresses().
bool visitLandingEntriesByAngle(fpga::Tile &tile, int pin, fpga::Coord aim, const DirectionMasks *directions,
                                       absl::FunctionRef<bool(int)> allow,
                                       absl::FunctionRef<bool(const fpga::CBType::TerminalEntry &)> visit,
                                       absl::FunctionRef<bool()> stopped)
{
    auto &type = *tile.cb_type;
    type.ensureDerivedMasks();
    const auto &arrivals = type.dsts_reaching_local.get(pin).nodes;
    return visitAllDestinationsByAngle(type, directions, aim - tile.coord, arrivals, [&](int dst)
    {
        return allow(dst) && visitAllCompactLandingEntries(type, pin, dst, visit, stopped);
    }, stopped);
}

// Build the Crossbar and pin fragments for a mapped terminal entry.
// Called by RouteEndpoints::compactIngress(), visitAllFastPathsToAnchor() and visitBackwardToTakeoff().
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

// Append terminal nodes from the root through the selected entry.
// Called by RouteEndpoints::TerminalSearch::visitTerminalIngress() and recursively by appendNodes().
void RouteEndpoints::TerminalSearch::appendNodes(
    const LocalNodePath &path, std::vector<LocalSearchNode> &nodes)
{
    if (path.parent)
        appendNodes(*path.parent, nodes);
    nodes.push_back(path.node);
}

// Emit the typed input path and its mapped pin.
// Called by TerminalSearch::visitTerminalIngress() and retainTypedDiagnostic().
void RouteEndpoints::TerminalSearch::appendSuffix(
    const LocalNodePath &path, fpga::Tile &target, int pin,
    std::vector<fpga::Wire> &suffix)
{
    appendLocalEndpointEdges(path, LocalSearchDirection::input, suffix);

    fpga::Wire endpoint;
    endpoint.type = fpga::Wire::WIRE_TILE_PIN;
    endpoint.from = endpoint.to = target.coord;
    endpoint.local = pin;
    endpoint.setPinDirection(fpga::TILE_PIN_INPUT);
    suffix.push_back(endpoint);
}

// Keep the longest diagnostic fragment sequence reached by this terminal search.
// Called by RouteEndpoints::TerminalSearch::visitTerminal() and its predecessor callback.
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
// Called by RouteEndpoints::TerminalSearch::visitTerminal().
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
    return visitAllSearchRange(0, entries.size(), [&](size_t index)
    {
        const auto &entry = entries[index];
        return entry.dst == dst && entry.joint == joint && entry.joint2 == joint2;
    });
}

// Check exact occupancy and packed-input reservations on a predecessor.
// Called by RouteEndpoints::TerminalSearch::visitTerminal().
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

// Compute a lower bound for Landing length using free typed connectivity toward the mapped sink pins.
// Called by landing_detail::visitAllLeasedIngresses() once per depth-ordered Landing search.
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
    bool complete = true;
    // Record the reachable predecessor graph once without imposing the active path's temporary leases.
    // Called for each mapped input pin and recursively for every distinct typed predecessor.
    const auto inspect = [&](const auto &self, const LocalSearchNode &node,
                             std::optional<size_t> next) -> void
    {
        if (!complete || !node.tile || !node.tile->cb_type ||
            !withinSearchWindow(node.tile->coord, target.coord, index.radius))
            return;
        auto *tile = node.tile;
        // Record all directed edges, including another path to an already expanded node.
        // Called by visitAllLocalArcs() when measuring distances for the next backward STEP.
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
        // Continue the depth measurement across dedicated links.
        // Called by visitAllLocalArcs() after processing a local node.
        const auto links = [&](const LocalArcPath &node)
        {
            const auto at = tile->coord;
            const auto id = numbers.at({tile, node.type, node.node});
            return visitAllIncomingLocalLinks(index, at, node.type, node.node, [&](const LocalSearchNode &source)
            {
                if (overshoot && source.tile != tile &&
                    overshoot->rejects(target.coord, at, source.tile->coord, corridor_target))
                {
                    depth.landing_excluded_by_overshoot = true;
                    return false;
                }
                self(self, source, id);
                return !complete;
            });
        };
        visitAllLocalArcs(*tile->cb_type, LocalSearchDirection::input, {node.type, node.node}, enter, links);
    };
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

// Log the Tile and typed node at a backward ingress.
// Called by RouteEndpoints::TerminalSearch::visitTerminalIngress().
void RouteEndpoints::TerminalSearch::debug_ingress(std::ostream *out, fpga::Tile &tile,
                                            fpga::CBNodeNameType type, int node)
{
    if (out)
        *out << "BACKWARD_INGRESS tile=(" << tile.coord.x << ',' << tile.coord.y
             << ") type=" << static_cast<int>(type) << " node=" << node << '\n';
}

// Offer a physical DST ingress within the current STEP and charge typed search work.
// Called by RouteEndpoints::TerminalSearch::visitTerminal().
SearchStep RouteEndpoints::TerminalSearch::visitTerminalIngress(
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

// Search typed Landing with live reservations and the physical entry mask, including reachable external LOCAL links.
// Called by landing_detail::visitAllLeasedIngresses() after the compact entries.
bool RouteEndpoints::TerminalSearch::visitTerminal(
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
        return visitTerminalIngress(path, target, index, decisions, result, stopped, pin, depth);
    };
    std::optional<bool> has_external_ingress;
    // Follow free predecessors and rule out disconnected external LOCAL chains.
    // Called by visitAllLocalPaths() during visitAllDedicatedInputs() for each typed Landing edge.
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
    const auto exhausted = [&](const LocalNodePath &path)
    {
        retainTypedDiagnostic(path, nullptr, target, pin, result);
    };
    const auto stop_learning = [&]
    {
        return docking->searchStopped() || remaining_ingress_expansions == 0 ||
               remaining_expansions == 0;
    };
    // Reserve the minimum remaining depth for this typed Landing node.
    // Called by visitAllLocalPaths() when this STEP has precomputed bounds.
    const auto minimum_remaining = [&](const LocalSearchNode &node) -> size_t
    {
        const auto &bounds = depth->minimum_depth;
        const auto entry = bounds.find({node.tile, node.type, node.node});
        return entry == bounds.end() ? 0 : entry->second;
    };
    // The index radius bounds topology lookup. The trace corridor bounds each resolved LOCAL link.
    // Start the angle-guided trace only after Landing reaches an eligible incoming DST.
    LocalPathSearch search{
        .enter = enter_path,
        .available = can_follow,
        .exhausted = exhausted,
        .stopped = stop_learning,
        .dst_callback_runs_nested_search = true,
        .physical_target_joints = physical_joints != NodeMask{} ? &physical_joints : nullptr,
    };
    if (depth)
    {
        search.depth = {depth->limit, &depth->cutoff};
        search.parent_budget = depth->budget;
        if (!depth->minimum_depth.empty())
            search.minimum_remaining.emplace(minimum_remaining);
    }
    const bool joined = visitAllDedicatedInputs(index, index.radius, search,
        {{&target, fpga::CB_NODE_LOCAL, pin}, nullptr}, &reserved_terminal_joints);
    if (!joined && result.success)
    {
        result.success = false;
        result.fragments.clear();
    }
    return joined;
}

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

// Suspend the explicit occupancy projection while real routing inspects live leases.
// Called by visitLeasedIngress() and the DriverStateScope destructor.
// Each restored snapshot belongs to a separate Crossbar.
void RouteEndpoints::DriverStateScope::release()
{
    if (!active)
        return;
    for (auto at = saved.rbegin(); at != saved.rend(); ++at)
        at->tile->cb.restoreLeases(at->live);
    active = false;
}

// Reapply the lease releases in a driver projection over current live occupancy.
// Called by visitLeasedIngress() after a rejected driver candidate.
// Each projected Crossbar has an independent live snapshot that must be recovered on exit.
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

// Release the terminal nodes claimed by this scope.
// Called on scope exit in RouteEndpoints::visitLeasedIngress().
// Each lease refers to a specific Tile, node type and bit.
RouteEndpoints::TerminalLeaseScope::~TerminalLeaseScope()
{
    release();
}

// Release the temporary leases of one backward Landing path.
// Called by visitLeasedIngress() and the TerminalLeaseScope destructor.
// Each ingress node belongs to an individual Tile and occupancy mask.
void RouteEndpoints::TerminalLeaseScope::release()
{
    if (leased)
        for (const auto &node : nodes)
            terminalMask(*node.tile, node.type).clearBit(node.node);
    leased = false;
}

// Lease only the selected ingress nodes; the recursive trace leases each hop.
// Called by RouteEndpoints::TerminalSearch::visitTerminalIngress(), landing_detail::visitAllLeasedIngresses() and TraceRouteBackward::visitBackward().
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

    // Expose the live occupancy behind the temporary Landing and driver projection.
    // Called by TracePathLeases before approving a reached placement.
    const auto release = [&]
    {
        leases.release();
        view.release();
    };
    // Recover the projected Landing if its nodes are still available after the rejected placement.
    // Called by TracePathLeases.
    // Each node in this typed ingress has a separate lease.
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
    TracePathLeases scope{nullptr, release, reacquire};
    auto scoped_ingress = ingress;
    scoped_ingress.trace_leases = &scope;
    return visitor(scoped_ingress);
}

// Describe one compact DST-to-LOCAL connection and the nodes it must lease.
// Called by landing_detail::visitAllLeasedIngresses() and visitTrunkLanding().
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

// Find free typed nodes and blockers, retaining the pin and JOINT masks from physical DSTs.
// Called by landing_detail::visitAllLeasedIngresses() for noncompact ingress.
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
    // Collect the free successor component and the first blockers of each physical path.
    // Called by visitAllLocalNodes() from both JUMP and dedicated LOCAL entries.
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
    const auto mark_from = [&](CBNodeNameType kind, int id)
    {
        visitAllLocalNodes(crossbar, LocalSearchDirection::output, kind, id, mark);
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
        // Add the outputs of dedicated links that feed an input or one of its predecessors.
        // Called for each input pin and recursively for dedicated links within this Tile.
        const auto inspect = [&](auto &visit, CBNodeNameType kind, int id) -> void
        {
            visitAllLocalNodes(crossbar, LocalSearchDirection::input, kind, id, [&](CBNodeNameType type, int node)
            {
                auto &nodes = inspected[type];
                if (nodes.testBit(node))
                    return SearchStep::stop;
                nodes.setBit(node);
                visitAllIncomingLocalLinks(index, at, type, node, [&](const LocalSearchNode &source)
                {
                    mark_from(type, node);
                    if (source.tile == &target)
                    {
                        mark_from(source.type, source.node);
                        visit(visit, source.type, source.node);
                    }
                    return false;
                });
                return SearchStep::expand;
            });
        };
        pins.for_each_set_bit([&](int pin)
        {
            inspect(inspect, CB_NODE_LOCAL, pin);
            return false;
        });
    }
    return reachable;
}

// Reconstruct a diagnostic suffix to a blocker already reached by physical ingress.
// Called by landing_detail::visitAllLeasedIngresses() after free entries fail.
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
    visitAllSearchNodes(*target.cb_type, CB_NODE_LOCAL, pins, [&](int pin)
    {
        if (stopped())
            return true;
        if (!search.available({&target, CB_NODE_LOCAL, pin}, target, pin))
            return false;

        std::array<NodeMask, CB_NODE_DST + 1> inspected;
        // Report reachable blockers without tracing any physical predecessor.
        // Called by visitAllLocalBackward() and visitAllLocalForward() for each distinct node in the sink Crossbar.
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

        // Follow free predecessors up to the physical ingress blockers.
        // Called by visitAllLocalBackward() and visitAllLocalForward() while reconstructing the diagnostic suffix.
        const auto available = [&](const LocalNodePath &, const LocalSearchNode &node)
        {
            return physical_blockers[node.type].testBit(node.node) ||
                ((node.type != CB_NODE_JOINT || !search.reserved_terminal_joints.testBit(node.node)) &&
                 search.available(node, target, pin));
        };

        const LocalPathSearch diagnostic{
            .enter = enter,
            .available = available,
            .exhausted = [](const LocalNodePath &) {},
            .stopped = stopped,
            .check_joint_deadends = false,
        };
        visitAllLocalBackward(LocalPinWalk{diagnostic, {{&target, CB_NODE_LOCAL, pin}, nullptr}});
        return !result.diagnostic_fragments.empty();
    });
}

// Check typed predecessors for a physical arrival, optionally requiring an external LOCAL link.
// Called by landing_detail::visitAllLeasedIngresses() before enumerating dedicated LOCAL Landing paths.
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
    // Bound the proof and test for a usable physical arrival.
    // Called by visitAllBackwardComponentNodes() at each local predecessor.
    const auto enter = [&](Tile &tile, CBNodeNameType type, int node, LandingLinks links, size_t)
    {
        const bool used_external_link = links == LandingLinks::remote_local;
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
    // Keep this proof on dedicated LOCAL links within the caller's corridor.
    // Called by visitAllBackwardComponentNodes() for physical predecessors.
    const auto follow = [&](const LocalSearchNode &from, Coord at, CBNodeNameType before, LandingLinks &links)
    {
        if (before != CB_NODE_LOCAL || !withinSearchWindow(at, target.coord, index.radius))
            return SearchStep::stop;
        if (overshoot && at != from.tile->coord &&
            overshoot->rejects(target.coord, from.tile->coord, at, corridor_target))
        {
            excluded_local_predecessor = true;
            return SearchStep::stop;
        }
        if (require_external_link && at != from.tile->coord)
            links = LandingLinks::remote_local;
        return SearchStep::expand;
    };
    return visitAllBackwardComponentNodes(index, {&target, CB_NODE_LOCAL, pin}, LandingLinks::jumps, enter, follow);
}

// Enumerate mapped pins and physical arrivals in the same order for every
// Backward Landing. Recheck live claims after each rejected continuation.
// Called by both the trace scheduler and the Forward prefix adapter.
namespace landing_detail
{
static bool visitAllLandingEntries(const LandingEntryPass &pass,
    LandingPinVisitor allow_pin, absl::FunctionRef<bool(int)> allow_dst,
    absl::FunctionRef<bool(int, const fpga::CBType::TerminalEntry &)> visit_compact,
    absl::FunctionRef<bool(LandingPinWalk)> visit_typed, absl::FunctionRef<bool()> stopped)
{
    const auto &[tile, pins, reserved] = pass.target;
    const auto *directions = pass.index.incomingDirections(tile);
    const auto visit_pins = [&](LandingPinVisitor visit)
    {
        return visitAllSearchNodes(*tile.cb_type, fpga::CB_NODE_LOCAL, pins, [&](int pin)
        {
            return !stopped() && allow_pin(pin) && visit(pin);
        });
    };
    const auto compact = [&](bool deferred)
    {
        return visit_pins([&](int pin)
        {
            if (tile.isPinNodeLeased(pin))
                return false;
            return visitLandingEntriesByAngle(tile, pin, pass.aim, directions, [&](int dst)
            {
                return (!pass.arrivals || pass.arrivals->testBit(dst)) && allow_dst(dst);
            }, [&](const fpga::CBType::TerminalEntry &entry)
            {
                const bool relay = entry.joint >= 0 || entry.joint2 >= 0;
                const bool later = pass.defer_relays && entry.dst != pass.held_dst && relay;
                return later == deferred &&
                       terminalEntryAvoidsReservedJoints(entry.joint, entry.joint2, reserved) &&
                       visit_compact(pin, entry);
            }, stopped);
        });
    };
    if (compact(false))
        return true;
    if (stopped() || pass.compact_only)
        return false;
    if (visit_typed(visit_pins))
        return true;
    return pass.defer_relays && !stopped() && compact(true);
}

// Keep admission and route completion independent. The leased continuation
// must finish before the compact or typed adapter releases its claims.
void visitAllLeasedIngresses(const LandingEntryPass &pass, const LandingEntryLeases &leases,
                             LeasedLanding visit)
{
    visitAllLandingEntries(pass, leases.allow_pin, [](int) { return true; },
        [&](int pin, const fpga::CBType::TerminalEntry &entry)
        {
            return leases.compact(pin, entry, visit);
        },
        [&](LandingPinWalk pins) { return leases.typed(pins, visit); }, leases.stopped);
}
} // namespace landing_detail

// Try compact and typed ingresses, reporting disconnection only after an untruncated search.
// Called by the Backward scheduler and canRuleOutFreeIngress().
void landing_detail::visitAllLeasedIngresses(const LandingEntryPass &pass,
                                             const LandingIngressWalk &walk,
                                             LeasedLanding continue_landing)
{
    // The typed terminal walk and mandatory-suffix leases expose the ingress
    // alone. Supply its depth while the suffix is still leased.
    const std::function<bool(const BackwardTerminalIngress &)> visitor =
        [&](const BackwardTerminalIngress &ingress)
        {
            return continue_landing(ingress, route_detail::routeSearchDepth(ingress.suffix));
        };
    const auto &[target, pins, reserved_terminal_joints] = pass.target;
    const auto source_hint = pass.aim;
    auto &index = pass.index;
    const auto &[endpoints, result, stopped, remaining_expansions, decisions, overshoot,
                 fixed_driver_position, depth, suffix, retained_suffix, path_states] = walk;
    if (suffix && retained_suffix)
    {
        // Keep incumbent leases in place and mark the rest of this compact ingress on the active path.
        TraceRouteBackward::HopLeases leases;
        for (const auto &node : suffix->nodes)
        {
            auto &state = path_states ? path_states->try_emplace(node.tile, node.tile->cb).first->second : node.tile->cb;
            leases.lease(RouteEndpoints::terminalMask(state, node.type), node.node);
        }
        visitor(*suffix);
        return;
    }
    if (suffix)
    {
        endpoints.visitLeasedIngress(*suffix, target, visitor);
        return;
    }
    bool may_have_ingress = false;
    const auto allow_dst = [&](int dst)
    {
        return target.incoming_dst_nodes.testBit(dst) ||
               bool(resolveBackwardSources(index, {target.coord.x, target.coord.y, dst}, true));
    };
    const auto visit_compact = [&](int pin, const fpga::CBType::TerminalEntry &entry)
    {
        if (!canUseLocalInput(endpoints.driverState(target), entry.dst, pin, {entry.joint, entry.joint2}))
            return false;
        auto ingress = RouteEndpoints::compactIngress(target, pin, entry);
        return endpoints.visitLeasedIngress(ingress, target, [&](const BackwardTerminalIngress &leased)
        {
            may_have_ingress = true;
            return visitor(leased);
        });
    };
    const auto visit_typed = [&](LandingPinWalk visit_pins)
    {
        bool excluded_local_predecessor = false;
        NodeMask physical_pins, physical_joints;
        std::array<NodeMask, fpga::CB_NODE_DST + 1> physical_blockers;
        const auto reachable = terminalNodesReachableFromIngress(target, pins, index, endpoints,
            reserved_terminal_joints, physical_pins, physical_joints, physical_blockers);
        RouteEndpoints::TerminalSearch typed_walk{&endpoints, visitor, remaining_expansions, reserved_terminal_joints, reachable};
        const fpga::Coord corridor_target = fixed_driver_position.value_or(source_hint);
        if (depth && !depth->first_pass && !depth->landing_bounds_ready)
            typed_walk.buildDepthBounds(target, pins, index, overshoot, corridor_target, *depth);
        if (depth)
            excluded_local_predecessor |= depth->landing_excluded_by_overshoot;
        const bool typed_done = visit_pins([&](int pin)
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
            // Check external Landing when a same-Tile arrival can coexist with disconnected LOCAL links.
            // Called by TerminalSearch::visitTerminal() at the first eligible external predecessor.
            const auto external_ingress_possible = [&]
            {
                return !same_tile_ingress || localIngressMayReachJump(typed_walk, target, pin, index,
                    corridor_target, overshoot, excluded_local_predecessor, true);
            };
            may_have_ingress = true;
            return typed_walk.visitTerminal(target, index, decisions, result, stopped, pin, corridor_target,
                                  overshoot, physical_joints, external_ingress_possible, depth);
        });
        if (typed_done || stopped || result.success)
            return true;
        result.free_terminal_ingress_disconnected =
            !excluded_local_predecessor && !may_have_ingress && !(depth && depth->cutoff) && !endpoints.searchStopped();
        if (!result.success && !stopped && result.diagnostic_fragments.empty())
            retainBlockedPhysicalIngress(typed_walk, target, pins & ~reachable[fpga::CB_NODE_LOCAL],
                                         physical_blockers, result);
        return false;
    };
    visitAllLandingEntries(pass, [](int) { return true; },
                           allow_dst, visit_compact, visit_typed, [&] { return stopped || result.success; });
}

// A leased ingress rules out reordering, but does not establish a route.
// Called by RouteDesign::routeFanoutConnection() before trying an occupied exit.
bool landing_detail::canRuleOutFreeIngress(const LandingTarget &target, fpga::Coord aim,
                                           BackwardResolveIndex &index, size_t work,
                                           const std::function<bool()> &cancel)
{
    if (!work || cancel())
        return false;
    RouteEndpoints::prepareBackwardTrace(index);
    RouteEndpoints endpoints;
    endpoints.search_cancel = &cancel;
    BackwardTakeoffRoute diagnostics;
    bool found = false;
    bool stopped = false;
    const auto observe = [&](const BackwardTerminalIngress &, size_t)
    {
        found = true;
        return true;
    };
    visitAllLeasedIngresses({target, aim, index}, {endpoints, diagnostics, stopped, work}, observe);
    return !found && !stopped && work && !diagnostics.expansion_limit_reached &&
           !endpoints.searchStopped() && !cancel();
}

} // namespace pnr
