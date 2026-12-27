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
#include "RouteDiagnostic.h"
#include "TraceRouteBackward.h"
#include "RouteSearchStack.h"
#include "InputRepairBudget.h"
#include "EndpointNodeLease.h"
#include "RoutePreemption.h"

#include <absl/container/flat_hash_set.h>

namespace pnr
{
using route_detail::ROUTE_POS_TRANSIT;

bool visitLandingEntriesByAngle(fpga::Tile &tile, int pin, fpga::Coord aim, const DirectionMasks *directions,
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

// Append terminal nodes from the root through the selected entry.
// Called by RouteEndpoints::TerminalSearch::enter() and recursively by appendNodes().
void RouteEndpoints::TerminalSearch::appendNodes(
    const LocalNodePath &path, std::vector<LocalSearchNode> &nodes)
{
    if (path.parent)
        appendNodes(*path.parent, nodes);
    nodes.push_back(path.node);
}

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
// Emit the typed input path and its mapped pin.
// Called by TerminalSearch::enter() and retainTypedDiagnostic().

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

} // namespace pnr
