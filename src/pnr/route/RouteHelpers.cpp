#include "FastSearchReplacement.h"
#include "RouteLanding.h"
#include "RouteTileVisit.h"
#include "RouteHelpers.h"
#include "RouteDebugFilter.h"

#include "Device.h"
#include "RouteEndpoints.h"
#include "FastSearch.h"
#include "LocalSearch.h"
#include "NetDesignatorIndex.h"
#include "RouteMoving.h"
#include "RouteSource.h"
#include "Tile.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <unordered_map>

using namespace fpga;

// Select the occupancy mask for the requested Crossbar node namespace.
// Called by RouteCongestionTrace::blocked(), RouteCongestionTrace::sameSnapshot(),
// RouteCongestionTrace::~RouteCongestionTrace(), RouteDesign::failRouting(),
// RouteDesign::sinkMoving(), RouteDesign::preemptLandingTerminal(),
// RouteDesign::preemptTakeoff(), attachSharedDestinationLocalFanout(), auditTileCongestionImpl(),
// dumpBackwardTerminalReport(), dumpNetRouteHistory(), landingTerminalCuts(), printMovingCandidateState(),
// printMovingTerminalAlternatives(), traceHistoryOwnerLookup() and watchedLease(), with calls in
// moving_test.cpp, partial_preemption.cpp and route_region_replay.cpp.
NodeMask fpga::congestionNodeMask(const CBState &state, CBNodeNameType type)
{
    switch (type)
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
        return {};
    }

}

bool pnr::route_detail::passthroughInputSourceEndpoint(rtl::Inst &inst, rtl::Inst *&source_inst,
                                                      std::string &source_port)
{
    // A generated source passthrough is fed by the real source pin through a
    // void net.
    if (!inst.cell_ref.peer)
    {
        return false;
    }

    auto kind = inst.cell_ref->attributes.find("scalepnr_passthrough");
    if (kind == inst.cell_ref->attributes.end() || kind->second != "source")
    {
        return false;
    }

    for (rtl::Conn &conn : inst.conns)
    {
        if (!conn.port_ref.peer || conn.port_ref->type != rtl::Port::PORT_IN)
        {
            continue;
        }

        rtl::Conn *driver = conn.follow();
        if (!driver || !driver->inst_ref.peer || !driver->port_ref.peer)
        {
            continue;
        }

        source_inst = driver->inst_ref.peer;
        source_port = driver->port_ref->makeName();
        return true;
    }

    return false;
}
// Recover the original source endpoint feeding a generated passthrough.
// Called by movingSourcePlacementOwner() and completeFanoutSeedBindings().
// Each connected input port can have a different upstream driver.

rtl::Inst *pnr::route_detail::movingSourcePlacementOwner(rtl::Inst *driver)
{
    return pnr::movingSourcePlacementTarget(driver, [](rtl::Inst *endpoint) -> rtl::Inst *
    {
        rtl::Inst *owner = nullptr;
        std::string owner_port;
        return passthroughInputSourceEndpoint(*endpoint, owner, owner_port) ? owner : nullptr;
    });
}
// Resolve the moving placement owner of a driver, including a generated passthrough.
// Called by traceFixedConnection(), traceMovingConnectionImpl(), movingSourceNeedsRelocation(), moveInputSources(), collectMovedConnections(), routeTaskOrFail(), routeWithDriverMoving() and driverMoving().

namespace pnr
{

bool appendLocalLanding(Tile &tile, int start, int pin,
                          const NodeMask &reserved_joints, std::vector<Wire> &path)
{
    if (pin < 0 || pin >= CB_MAX_NODES)
        return false;
    return appendLocalLanding(tile, CB_NODE_LOCAL, start, NodeMask{0, 1} << pin,
                                reserved_joints, path);
}
// Materialize an ordinary LOCAL-to-LOCAL path inside one Crossbar.
// Called by traceFixedConnection(), traceMovingConnection() and groundLocalTrunk().

bool appendLocalLanding(Tile &tile, CBNodeNameType kind, int start,
                          const NodeMask &pins, const NodeMask &reserved_joints, std::vector<Wire> &path)
{
    if (start < 0 || start >= CB_MAX_NODES)
        return false;
    const auto busy_locals = tile.cb.local_busy.nodes | tile.pin_state.leased_nodes;
    const auto free_pins = pins & ~busy_locals;
    if (free_pins == NodeMask{})
        return false;
    if (kind == CB_NODE_LOCAL && free_pins.testBit(start))
        return true;
    if (kind == CB_NODE_LOCAL && tile.input_local_reservations.contains(start))
        return false;

    const auto busy_joints = tile.cb.joint_busy.nodes | reserved_joints;
    const auto nodes = findLocalInputPath(tile, kind, NodeMask{0, 1} << start, free_pins,
        [&](const LocalEndpointNode &node)
        {
            if (node.type == CB_NODE_JOINT)
                return !busy_joints.testBit(node.value);
            return !busy_locals.testBit(node.value) &&
                   (free_pins.testBit(node.value) || !tile.input_local_reservations.contains(node.value));
        });
    if (nodes.empty())
        return false;

    for (size_t index = 1; index < nodes.size(); ++index)
    {
        const auto &from = nodes[index - 1];
        const auto &to = nodes[index];
        auto &edge = path.emplace_back();
        edge.type = Wire::WIRE_ROUTE_EDGE;
        edge.from = edge.to = tile.coord;
        edge.from_node_type = from.type;
        edge.from_node = from.value;
        edge.to_node_type = to.type;
        edge.to_node = to.value;
        if (index == 1 && kind == CB_NODE_LOCAL)
            edge.local = start;
    }

    return true;
}
// Materialize the free LOCAL and JOINT suffix returned by findLocalInputPath().
// Called by attachSharedDestinationLocalFanout() and the LOCAL-to-LOCAL overload.
// Each arc must record its two typed nodes in route order.
namespace
{

std::unordered_map<rtl::Module *, rtl::NetDesignatorIndex> module_net_designators;

// Test whether any ingress DST can reach this LOCAL.
// Called by supportsLocalNodes().
bool anyDstCanReachLocal(const fpga::CBType &cb_type, int local)
{
    if (local < 0 || local >= CB_MAX_NODES)
    {
        return false;
    }

    return cb_type.dsts_reaching_local.get(local).nodes != NodeMask{};
}

// Find a DST-to-LOCAL path whose typed arcs exceed the compact terminal table.
// Called by routeTileHasIncomingForLocalNodes() and supportsLocalNodes().
// Each predecessor changes the typed node to visit next and may lead back to a node already seen.
bool hasTypedDstInputEntry(const CBType &cb, int local, const NodeMask *incoming)
{
    if (cb.local_reachable_joints.get(local).nodes == NodeMask{} ||
        (incoming && *incoming == NodeMask{}))
        return false;

    std::array<NodeMask, CB_NODE_DST> visited{};
    return traverseLocalNodes(cb, LocalSearchDirection::input, CB_NODE_LOCAL, local,
        [&](CBNodeNameType type, int node)
        {
            if (type == CB_NODE_DST)
                return !incoming || incoming->testBit(node) ? SearchStep::done : SearchStep::stop;
            if (visited[type].testBit(node))
                return SearchStep::stop;
            visited[type].setBit(node);
            return SearchStep::expand;
        });
}

// Sign-extend a four-bit routing offset for diagnostics.
// Called by debugJumpDeltaX() and debugJumpDeltaY().
int debugDecodeSigned4(int value)
{
    value &= 0xf;
    return (value & 0x8) ? value - 16 : value;
}

// Match a physical pin's direction to the requested endpoint direction.
// Called by matchingPins().
bool pinDirectionMatches(const fpga::Pin &pin, fpga::TilePinNameType direction)
{
    return pin.direction == fpga::Pin::PIN_INOUT ||
           (direction == fpga::TILE_PIN_INPUT &&
            pin.direction == fpga::Pin::PIN_INPUT) ||
           (direction == fpga::TILE_PIN_OUTPUT &&
            pin.direction == fpga::Pin::PIN_OUTPUT);
}

// Strip a port's trailing digits to obtain its unnumbered stem.
// Called by compatiblePort().
// The length of the numeric suffix depends on the trailing characters in this port name.
std::string portStem(std::string name)
{
    while (!name.empty() &&
           std::isdigit(static_cast<unsigned char>(name.back())))
    {
        name.pop_back();
    }

    return name;
}

// Match physical and logical pins by name or by unnumbered stem.
// Called by matchingPins().
bool compatiblePort(const std::string &logical, const std::string &physical)
{
    return logical == physical ||
           (!logical.empty() && portStem(logical) == portStem(physical));
}

} // namespace

// Net, binding and instance lookups.
// Called by RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::movingSourceNeedsRelocation(), allIncidentRoutesComplete(),
// completeFanoutSeedBindings(), completeSourceBindings(),
// hasCompleteSourceExitBinding() and incompleteMovingSourceBindings().
rtl::Module *parentModule(rtl::Inst &inst)
{
    if (!inst.cell_ref.peer || !inst.cell_ref->module_ref.peer)
    {
        return nullptr;
    }

    return inst.cell_ref->module_ref->parent_ref.peer;
}

// Resolve the module referenced by the top instance's cell.
// Called by RouteVCC::prepareConstantDesign().
rtl::Module *topModule(const rtl::Inst &top)
{
    return top.cell_ref.peer ? top.cell_ref.peer->module_ref.peer : nullptr;
}

// Resolve a placed instance port to a stable net endpoint reference.
// Called by attachNetRoute().
// Each connection references a port whose name must be compared.
Referable<rtl::Port> *findInstPort(rtl::Inst *inst,
                                   const std::string &port_name)
{
    if (!inst || port_name.empty())
    {
        return nullptr;
    }

    for (auto &conn : inst->conns)
    {
        if (conn.port_ref.peer && conn.port_ref->name == port_name)
        {
            return conn.port_ref.peer;
        }

    }

    return nullptr;
}

// Resolve a numeric connection designator through an append-aware module index.
// Called by RouteDesign::collectRouteTasks(), RouteDesign::driverMoving(),
// RouteDesign::movingInputTasks(), RouteDesign::prepareRouteTaskEndpoints(), RouteDesign::routeOutTry(),
// TaskCongestionDiagnostic::definition(), generatedPassthroughNeighbors(), incidentRouteNets() and
// movingFocusEndpointClosure().
//
// Adding one passthrough net must not rebuild the index of the whole design.
rtl::Net *findNetByDesignator(rtl::Inst &inst, int designator)
{
    if (!inst.cell_ref.peer || !inst.cell_ref->module_ref.peer)
    {
        return nullptr;
    }

    rtl::Module *parent = inst.cell_ref->module_ref->parent_ref.peer;
    if (!parent)
    {
        return nullptr;
    }

    return module_net_designators[parent].find(*parent, designator);
}

// Find the physical net with the given designator in the instance's parent module.
// Called by RouteClocks::routeDesign().
// Net designators are stored on individual net objects in the parent module.
rtl::Net *findNetByDesignatorLinear(rtl::Inst &inst, int designator)
{
    if (!inst.cell_ref.peer || !inst.cell_ref->module_ref.peer)
    {
        return nullptr;
    }

    rtl::Module *parent = inst.cell_ref->module_ref->parent_ref.peer;
    if (!parent)
    {
        return nullptr;
    }

    for (auto &net : parent->nets)
    {
        if (std::find(net.designators.begin(), net.designators.end(),
                      designator) != net.designators.end())
        {
            return &net;
        }

    }

    return nullptr;
}

// Discard module indexes before a new routing transaction can edit existing net identities; passthrough appends are indexed incrementally within a run.
// Called by RouteDesign::routeDesign().
void resetModuleNetDesignatorIndex()
{
    module_net_designators.clear();
}

// Look up the distributed net in the same append-aware module index.
// Called by incidentRouteNets().
rtl::Net *findIndexedDistributedConstantNet(rtl::Module &module, bool one)
{
    return module_net_designators[&module].findDistributedConstant(module, one);
}

// Look up a module net by its exact name.
// Called by RouteVCC::prepareConstantDesign().
// Names must be compared against the module's individual net objects.
rtl::Net *findModuleNetByName(rtl::Module &module, const std::string &name)
{
    for (rtl::Net &net : module.nets)
    {
        if (net.name == name)
        {
            return &net;
        }

    }

    return nullptr;
}

// Locate the generated constant source of the requested polarity in the instance tree.
// Called by RouteVCC::prepareConstantDesign() and findConstantSource().
// Each child may contain a source or a subtree with the requested constant polarity.
rtl::Inst *findConstantSource(rtl::Inst &root, bool one)
{
    for (rtl::Inst &child : root.insts)
    {
        if (child.cell_ref.peer &&
            child.cell_ref->attributes.contains("scalepnr_constant") &&
            child.cell_ref->attributes.at("scalepnr_constant") == "1" &&
            child.cell_ref->attributes.contains("scalepnr_constant_role") &&
            child.cell_ref->attributes.at("scalepnr_constant_role") ==
                "source" &&
            (child.cell_ref->attributes.contains("scalepnr_constant_value")
                 ? child.cell_ref->attributes.at("scalepnr_constant_value") ==
                       (one ? "1" : "0")
                 : one))
        {
            return &child;
        }

        if (rtl::Inst *nested = findConstantSource(child, one))
        {
            return nested;
        }

    }

    return nullptr;
}

// Choose a generated designator above the module's existing designators.
// Called by RouteVCC::prepareConstantDesign().
// The maximum depends on every numeric alias attached to each net.
int nextGeneratedDesignator(const rtl::Module &module)
{
    int next = 100000000;
    for (const rtl::Net &net : module.nets)
    {
        for (int designator : net.designators)
        {
            next = std::max(next, designator + 1);
        }

    }

    return next;
}

// Check whether any device Tile supplies the requested distributed constant.
// Called by RouteVCC::prepareConstantDesign().
bool hasDistributedSources(const fpga::Device &device, bool one)
{
    return std::any_of(device.tile_grid.begin(), device.tile_grid.end(),
                       [one](const Referable<fpga::Tile> &tile)
                       {
                           return tile.cb_type &&
                                  (one ? tile.cb_type->constant_one_nodes
                                       : tile.cb_type->constant_zero_nodes) !=
                                      NodeMask{};
                       });
}

// Resolve a binding from its endpoint ports, instances and route name.
// Called by RouteDesign::collectRouteTasks(), RouteDesign::sinkMoving(),
// RouteDesign::routeDistributedLocalTask() and RouteDesign::routeFanoutConnection().
rtl::NetRouteBinding *findNetRouteBinding(rtl::Net &net, const rtl::Inst &from,
                                          const rtl::Inst &to,
                                          const std::string &from_port,
                                          const std::string &to_port,
                                          const std::string &route_name)
{
    rtl::NetRouteLookup lookup =
        net.findRouteBinding(&from, &to, from_port, to_port, route_name);
    if (lookup.index != std::numeric_limits<size_t>::max())
    {
        return &net.routes[lookup.index];
    }

    return nullptr;
}

// Locate a binding by its owning instance and wire-vector index.
// Called by RouteDesign::routeFanoutConnection(), RouteDesign::routeNetTaskImpl() and rotateFanoutBranch().
// The owner and storage index must match the same binding record.
size_t findNetRouteBindingIndex(const rtl::Net &net, const rtl::Inst &owner,
                                size_t owner_route_index)
{
    for (size_t i = 0; i < net.routes.size(); ++i)
    {
        const rtl::NetRouteBinding &binding = net.routes[i];
        if (binding.owner == &owner && binding.route_index == owner_route_index)
        {
            return i;
        }

    }

    return std::numeric_limits<size_t>::max();
}

// Return mutable wire storage for the route matching these endpoints.
// Called by RouteDesign::failRouting(), RouteDesign::logRouteTaskDecision(),
// RouteDesign::sinkMoving(), RouteDesign::driverMoving(),
// RouteDesign::movingSourceNeedsRelocation(), RouteDesign::performMovingRelocation(),
// RouteDesign::prepareFanoutBatchTask(), RouteDesign::repairCutRoute(), RouteDesign::routeDesign(),
// RouteDesign::routeNetTaskImpl(), RouteDesign::routeTaskBatch(), RouteDesign::routeTaskIsComplete(),
// RouteDesign::routeTaskOrFail(), RouteDesign::tryCompleteMovingSourcePrefix(),
// TaskCongestionDiagnostic::reportActiveTasks(), TaskCongestionDiagnostic::state(),
// dumpBasicUnfinishedDiagnosticsLog(), dumpRouteTask(), dumpTaskLastHopOptions() and findBoundRoute().
std::vector<Wire> *findBoundRoute(rtl::Net *net, rtl::Inst *from, rtl::Inst *to,
                                  const std::string &from_port,
                                  const std::string &to_port,
                                  const std::string &route_name)
{
    if (!net)
    {
        return nullptr;
    }

    rtl::NetRouteLookup lookup =
        net->findRouteBinding(from, to, from_port, to_port, route_name);
    if (lookup.index == std::numeric_limits<size_t>::max())
    {
        return nullptr;
    }

    if (lookup.count == 1)
    {
        rtl::NetRouteBinding &binding = net->routes[lookup.index];
        if (!binding.owner ||
            binding.route_index >= binding.owner->wires.size())
        {
            return nullptr;
        }

        return &binding.owner->wires[binding.route_index];
    }

    std::vector<Wire> *complete_match = nullptr;
    for (rtl::NetRouteBinding &binding : net->routes)
    {
        if (binding.route_name != route_name || binding.from != from ||
            binding.to != to || binding.from_port != from_port ||
            binding.to_port != to_port || !binding.owner ||
            binding.route_index >= binding.owner->wires.size())
        {
            continue;
        }

        std::vector<Wire> *route = &binding.owner->wires[binding.route_index];
        // Retargeted passthrough bindings can temporarily share endpoint
        // identity. Finish every incomplete physical binding before accepting a
        // complete twin.
        if (!routeIsComplete(*route))
        {
            return route;
        }

        if (!complete_match)
        {
            complete_match = route;
        }

    }

    return complete_match;
}

// Return read-only wire storage for the route matching these endpoints.
// No in-tree callers.
const std::vector<Wire> *
findBoundRoute(const rtl::Net *net, const rtl::Inst *from, const rtl::Inst *to,
               const std::string &from_port, const std::string &to_port,
               const std::string &route_name)
{
    return findBoundRoute(
        const_cast<rtl::Net *>(net), const_cast<rtl::Inst *>(from),
        const_cast<rtl::Inst *>(to), from_port, to_port, route_name);
}

// Find the index of a wire vector owned by the instance.
// Called by RouteDesign::sinkMoving(), RouteDesign::routeFanoutConnection(), RouteDesign::routeNetTaskImpl() and rotateFanoutBranch().
// The requested address must be compared with the address of each owned wire vector.
size_t findRouteIndex(const rtl::Inst &inst, const std::vector<Wire> *route)
{
    for (size_t i = 0; i < inst.wires.size(); ++i)
    {
        if (&inst.wires[i] == route)
        {
            return i;
        }

    }

    return std::numeric_limits<size_t>::max();
}

// Check whether the net or the specified endpoint connection is marked void.
// Called by RouteDesign::movingInputTasks(), RouteDesign::routeNetTaskImpl(),
// RouteDesign::routeTaskIsComplete(), movingInputEndpointFailure(), netBindingIsVoid() and
// tryDirectResourceRoute().
// Only the connection for the requested port determines the endpoint's void status.
bool netEndpointIsVoid(const rtl::Net &net, rtl::Inst *endpoint,
                       const std::string &port)
{
    if (net.void_net)
    {
        return true;
    }

    if (!endpoint)
    {
        return false;
    }

    for (rtl::Conn &conn : endpoint->conns)
    {
        if (conn.port_ref.peer && conn.port_ref->makeName() == port)
        {
            return net.designatorIsVoid(conn.port_ref->designator);
        }

    }

    return false;
}

// Check whether the binding's sink belongs to a void connection.
// Called by RouteDesign::requeueNet(), allIncidentRoutesComplete(),
// countIncompleteRouteBindings().
bool netBindingIsVoid(const rtl::Net &net, const rtl::NetRouteBinding &binding)
{
    return netEndpointIsVoid(net, binding.to, binding.to_port);
}

// Compare canonical physical driver pins rather than logical net aliases.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::movingSourceNeedsRelocation(), RouteDesign::sourceTreeHasCompleteExit(),
// RouteDesign::sourceTreeRouteCount(), RouteDesign::sourceTreeTouchesFinishedInst(),
// RouteDesign::unrouteSourceTree(), TaskCongestionDiagnostic::definition(),
// attachSharedDestinationLocalFanout(), completeIndexedFanoutSeedBindings(), completeSourceBindings(),
// hasCompleteSourceExitBinding(), incompleteMovingSourceBindings(), reuseCompletedMovedInput() and
// traceMovingConnection().
//
// Missing endpoints never form a valid shared source tree.
bool samePhysicalSource(const rtl::Inst *left, const std::string &left_port,
                        const rtl::Inst *right, const std::string &right_port)
{
    return rtl::sameRouteSource(left, left_port, right, right_port);
}

// Return the full hierarchical instance name for stable identification.
// Called by movingClusterKey() and strictMoveCluster().
std::string stableInstName(rtl::Inst *inst)
{
    return inst ? inst->makeName(std::numeric_limits<size_t>::max())
                : std::string{};
}

// Collect black-box leaf instances from the design hierarchy.
// Called by RouteClocks::routeDesign() and collectLeafInsts().
// The leaves belong to separate branches of the instance hierarchy.
void collectLeafInsts(rtl::Inst &inst, std::vector<rtl::Inst *> &out)
{
    if (inst.cell_ref.peer && inst.cell_ref->module_ref.peer &&
        inst.cell_ref->module_ref->is_blackbox)
    {
        out.push_back(&inst);
        return;
    }

    for (auto &child : inst.insts)
    {
        collectLeafInsts(child, out);
    }

}

// Recognize an instance generated as a routing passthrough.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::movingSourceNeedsRelocation(), appendAttachedPassthroughs(), appendUniquePassthroughNeighbor(),
// movingFocusEndpointClosure(), movingPlacementTarget() and passthroughMovesWithCluster().
bool isGeneratedPassthroughInst(rtl::Inst *inst)
{
    if (!inst || !inst->cell_ref.peer)
    {
        return false;
    }

    auto it = inst->cell_ref->attributes.find("scalepnr_passthrough");
    return it != inst->cell_ref->attributes.end() &&
           (it->second == "source" || it->second == "target");
}

// Check for a complete sibling route while excluding the specified binding.
// Called by RouteDesign::requeueNet().
// Each sibling's stored route must be checked independently for completeness.
bool netHasCompleteRouteExcept(rtl::Net &net, size_t skip_index)
{
    for (size_t index = 0; index < net.routes.size(); ++index)
    {
        if (index == skip_index)
        {
            continue;
        }

        rtl::NetRouteBinding &binding = net.routes[index];
        if (!binding.owner ||
            binding.route_index >= binding.owner->wires.size())
        {
            continue;
        }

        if (routeIsComplete(binding.owner->wires[binding.route_index]))
        {
            return true;
        }

    }

    return false;
}

// Test whether the binding contains a routed exit from its physical source.
// Called by RouteDesign::sourceTreeHasCompleteExit(), completeFanoutSeedBindings(),
// completeIndexedFanoutSeedBindings(), completeSourceBindings() and hasCompleteSourceExitBinding().
bool bindingHasRoutedSourceExit(const rtl::NetRouteBinding &binding)
{
    if (!binding.owner || binding.route_index >= binding.owner->wires.size())
    {
        return false;
    }

    const std::vector<Wire> &route = binding.owner->wires[binding.route_index];
    return routeIsComplete(route) && routeHasFabricFragments(&route);
}

// Check whether this physical output already has a completed source-tree exit.
// Called by RouteDesign::logRouteTaskDecision().
// Bindings on different nets must be checked against the actual physical port and wire storage.
bool hasCompleteSourceExitBinding(rtl::Inst &inst, const std::string &port)
{
    rtl::Module *module = parentModule(inst);
    if (!module)
    {
        return false;
    }

    // Fanout mode requires an existing completed source tree. Its branches may
    // reuse downstream fabric or grow another takeoff from that same output.
    for (auto &net_ref : module->nets)
    {
        rtl::Net &net = net_ref;
        for (const rtl::NetRouteBinding &binding : net.routes)
        {
            if (samePhysicalSource(binding.from, binding.from_port, &inst,
                                   port) &&
                bindingHasRoutedSourceExit(binding))
            {
                return true;
            }

        }

    }

    return false;
}

// Tile, crossbar and endpoint checks.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::repairTaskGapsImpl(), RouteDesign::routeFanoutConnection(), RouteOwnerQueries::allMatch(),
// RouteRepair::collectSharedRepairEdges(), RouteRepair::repairFromSource(),
// attachNetRoute(), attachSharedDestinationLocalFanout(), auditRouteCompletion(), auditTileCongestionImpl(),
// canPreemptNetRouteFromNodes(), commitPreparedRoute(), dumpContinuationOptionsLog(),
// dumpRouteFragmentDiagnostics(), firstTakeoffEnd(), logBackwardJoinState(), movingConnectedPrefixSize(),
// netNodeBindingSummary(), preserveSurvivingSourcePrefix(), retainedRoutePrefixSize(),
// reuseCompletedMovedInput(), routeNodeCut(), routeUsesNode(), samePhysicalFragment(),
// srcOwnerBindingForDump() and traceHistoryOwnerLookup().
bool sameCoord(const Coord &a, const Coord &b)
{
    return a.x == b.x && a.y == b.y;
}

// Calculate Manhattan distance between two Tile coordinates.
// Called by RouteDesign::driverMoving(), RouteDesign::routeFanoutConnection() and RouteDesign::tryCompleteMovingSourcePrefix().
int routeDistance(const Coord &a, const Coord &b)
{
    return std::abs(a.x - b.x) + std::abs(a.y - b.y);
}

// Recover the owning instance from its embedded Tile reference.
// Called by RouteDesign::sinkMoving(), TaskCongestionDiagnostic::definition(), dumpFailureTileContents() and siteOccupied().
rtl::Inst *instFromTileRef(RefBase<Referable<fpga::Tile>> *tile_ref)
{
    if (!tile_ref)
    {
        return nullptr;
    }

    Ref<fpga::Tile> *ref = Ref<fpga::Tile>::fromBase(tile_ref);
    return reinterpret_cast<rtl::Inst *>(reinterpret_cast<char *>(ref) -
                                         offsetof(rtl::Inst, tile));
}

// Check whether another placed instance occupies the requested site.
// Called by placeClockBuffer().
// Each incoming Tile reference identifies a different placed instance and site.
bool siteOccupied(fpga::Tile &tile, int site_index)
{
    for (RefBase<Referable<fpga::Tile>> *peer :
         static_cast<Referable<fpga::Tile> *>(&tile)->getPeers())
    {
        rtl::Inst *inst = instFromTileRef(peer);
        if (inst && inst->pos == site_index)
        {
            return true;
        }

    }

    return false;
}

// Match the cell type to a compatible physical site type.
// Called by endpointNodes() and placeClockBuffer().
bool compatibleSiteType(const rtl::Inst &inst, const fpga::SiteModel &site)
{
    if (!inst.cell_ref.peer || inst.cell_ref.peer->type.empty() ||
        site.type.empty())
    {
        return false;
    }

    const std::string &cell_type = inst.cell_ref.peer->type;
    return cell_type == site.type || site.type.starts_with(cell_type) ||
           cell_type.starts_with(site.type);
}

// Collect direction-compatible site pins, preferring exact port names.
// Called by endpointNodes() and placeClockBuffer().
// Site pins have distinct directions, names and relative match priorities.
std::vector<const fpga::Pin *> matchingPins(const fpga::SiteModel &site,
                                            const std::string &logical_port,
                                            fpga::TilePinNameType direction)
{
    std::vector<const fpga::Pin *> exact;
    std::vector<const fpga::Pin *> compatible;
    for (const fpga::Pin &pin : site.pins)
    {
        if (!pinDirectionMatches(pin, direction))
        {
            continue;
        }

        if (pin.port == logical_port)
        {
            exact.push_back(&pin);
        }

        else if (compatiblePort(logical_port, pin.port))
        {
            compatible.push_back(&pin);
        }

    }

    exact.insert(exact.end(), compatible.begin(), compatible.end());
    return exact;
}

// Recognize an input or output package buffer by cell type.
// Called by RouteDesign::routeFanoutConnection(), traceFixedConnection() and traceMovingConnection().
bool isIOBEndpoint(const rtl::Inst &inst)
{
    return inst.cell_ref.peer && (inst.cell_ref.peer->type == "IBUF" ||
                                  inst.cell_ref.peer->type == "OBUF");
}

// Look up the cell type in the technology's I/O buffer-port table.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::moveUnfinishedDestinationImpl(), RouteDesign::driverMoving(),
// RouteDesign::performMovingRelocation(), RouteDesign::routeTaskOrFail(), makeEndpointWire()
// and routeTileEndpointNodes().
bool isIoBuffer(const rtl::Inst &inst,
                const std::multimap<std::string, std::string> &buffer_ports)
{
    return buffer_ports.find(inst.cell_ref.peer->type) != buffer_ports.end();
}

// Compare the physical source pin of an existing fragment with the placed output port.
// Called by sourceLocalOwnedByDifferentEndpoint().
bool sameSourceEndpoint(const Wire &existing, rtl::Inst &from,
                        const std::string &from_port, int local)
{
    if (!from.tile.peer || !from.cell_ref.peer)
    {
        return false;
    }

    const fpga::WireEndpoint &endpoint = existing.endpoint();
    const int resource_node = from.tile->getResourceNodeNum(
        from.cell_ref->type, from_port, from.pos, fpga::TILE_PIN_OUTPUT, local);
    const bool resource_node_matches = endpoint.resource_node < 0 ||
                                       resource_node < 0 ||
                                       endpoint.resource_node == resource_node;
    return endpoint.pin_dir == fpga::TILE_PIN_OUTPUT && existing.local == local &&
           endpoint.resource == from.tile->coord && existing.pos == from.pos &&
           endpoint.cell_type == from.cell_ref->type &&
           endpoint.port == from_port && resource_node_matches;
}

// Test whether the Tile has a physical Crossbar type.
// Called by routeTileCandidates(), supportsLocalNodes() and supportsOutputLocalNodes().
bool isConcreteRouteTile(const Tile &tile)
{
    return tile.cb_type != nullptr;
}

// Check whether the Crossbar supports any of the requested endpoint LOCALs.
// Called by routeTileCandidates() and routeTileEndpointNodes().
bool supportsLocalNodes(const Tile &tile, NodeMask nodes)
{
    if (!isConcreteRouteTile(tile))
    {
        return false;
    }

    if (nodes == NodeMask{})
    {
        return true;
    }

    return nodes.for_each_set_bit(
        [&](int local)
        {
            tile.cb_type->ensureDerivedMasks();
            if (anyDstCanReachLocal(*tile.cb_type, local))
                return true;
            return hasLocalInputEntry(*tile.cb_type, local) ||
                   hasTypedDstInputEntry(*tile.cb_type, local, nullptr);
        });
}

// Check whether a requested output LOCAL can drive an exit on this Crossbar.
// Called by RouteDesign::routePlacedConnection(), anyFreeRoutableOutputCandidate(),
// anyRoutableOutputCandidate(), routeTileCandidates() and routeTileEndpointNodes().
bool supportsOutputLocalNodes(const Tile &tile, NodeMask nodes)
{
    if (!isConcreteRouteTile(tile))
    {
        return false;
    }

    if (nodes == NodeMask{})
    {
        return true;
    }

    return nodes.for_each_set_bit(
        [&](int local) { return isRoutableOutputLocal(tile, local); });
}

// Resolve the physical routing Tile and return its incoming DST mask.
// Called by RouteDesign::driverMoving(), RouteDesign::repairTaskGapsImpl(), routeTileCandidates(),
// routeTileHasIncomingForLocalNodes(), traceFixedConnection(), traceMovingConnection() and
// visitTrunkLanding().
NodeMask incomingDstMaskForRouteTile(Tile &tile)
{
    fpga::Device &device = fpga::Device::current();
    Tile *route_tile = device.routeTile(tile);
    return route_tile ? route_tile->incoming_dst_nodes : NodeMask{};
}

// Test whether a physical arrival or LOCAL relay can reach a requested input.
// Called by routeTileCandidates().
bool routeTileHasIncomingForLocalNodes(Tile &tile, NodeMask local_nodes)
{
    if (!tile.cb_type || local_nodes == NodeMask{})
    {
        return false;
    }

    tile.cb_type->ensureDerivedMasks();
    NodeMask incoming_dsts = incomingDstMaskForRouteTile(tile);
    bool reachable = false;
    local_nodes.for_each_set_bit(
        [&](int local)
        {
            if ((tile.cb_type->dsts_reaching_local.get(local).nodes &
                 incoming_dsts) != NodeMask{})
            {
                reachable = true;
                return true;
            }

            if (hasLocalInputEntry(*tile.cb_type, local) ||
                hasTypedDstInputEntry(*tile.cb_type, local, &incoming_dsts))
            {
                reachable = true;
                return true;
            }

            return false;
        });
    return reachable;
}

// Check whether this Tile serves the binding's placed driver.
// Called by RouteDesign::preemptTakeoff().
bool bindingFromTile(const rtl::NetRouteBinding &binding, const Tile &tile)
{
    return binding.from && binding.from->tile.peer &&
           pnr::endpointRouteTileMatches(binding.from->tile->coord,
                                         binding.from->tile->cb_coord,
                                         tile.coord);
}

// Check whether this Tile serves the binding's placed sink.
// Called by RouteDesign::preemptTakeoff() and bindingGroundsInTile().
bool bindingToTile(const rtl::NetRouteBinding &binding, const Tile &tile)
{
    return binding.to && binding.to->tile.peer &&
           pnr::endpointRouteTileMatches(
               binding.to->tile->coord, binding.to->tile->cb_coord, tile.coord);
}

// Check whether the binding's final Landing protects an endpoint on this Tile.
// Called by RouteDesign::preemptLandingTerminal() and preemptTakeoff().
bool bindingGroundsInTile(rtl::NetRouteBinding &binding, const Tile &tile)
{
    std::vector<Wire> *route = fpga::routeBindingStorage(binding);
    return pnr::landingOwnerProtectsEndpoint(
        bindingToTile(binding, tile), route && routeIsComplete(*route));
}

// A resource Tile and its mapped routing CB identify the same destination.
// Called by TraceRouteForward::canFinishJump(), TraceRouteForward::isDeadend() and TraceRouteForward::traceForwardPath().
bool isDestinationRouteTile(const fpga::Tile &anchor, fpga::Coord destination)
{
    if (anchor.coord == destination)
        return true;
    const auto *resource =
        fpga::Device::current().getTile(destination.x, destination.y);
    return resource && resource->cb_coord == anchor.coord;
}

// Map a signed coordinate delta to a routing direction index.
// Called by offsetMatchesDirection() and routeTileCandidates().
int directionIndexForDelta(int dx, int dy)
{
    int sx = (dx > 0) - (dx < 0);
    int sy = (dy > 0) - (dy < 0);
    if (sx > 0 && sy == 0)
    {
        return 0;
    }

    if (sx > 0 && sy < 0)
    {
        return 1;
    }

    if (sx == 0 && sy < 0)
    {
        return 2;
    }

    if (sx < 0 && sy < 0)
    {
        return 3;
    }

    if (sx < 0 && sy == 0)
    {
        return 4;
    }

    if (sx < 0 && sy > 0)
    {
        return 5;
    }

    if (sx == 0 && sy > 0)
    {
        return 6;
    }

    if (sx > 0 && sy > 0)
    {
        return 7;
    }

    return -1;
}

// Check whether a physical offset points in the requested direction.
// Called by routeTileCandidates().
bool offsetMatchesDirection(int dx, int dy, int direction)
{
    if (dx == 0 && dy == 0)
    {
        return direction < 0;
    }

    return directionIndexForDelta(dx, dy) == direction;
}

// Test whether a candidate coordinate lies inside the square RouteEndpoints window.
// No in-tree callers.
bool inDockWindow(const fpga::Coord &coord, const fpga::Coord &target,
                  int radius)
{
    return std::abs(coord.x - target.x) <= radius &&
           std::abs(coord.y - target.y) <= radius;
}

// Verify the typed wire edge against the physical device connectivity.
// Called by RouteDesign::sinkMoving(), commitPreparedRoute(), movingConnectedPrefixSize() and takeoffArcsExist().
bool numericRouteEdgeExists(const Wire &wire)
{
    auto &device = fpga::Device::current();
    Tile *from = device.getTile(wire.from.x, wire.from.y);
    Tile *to = device.getTile(wire.to.x, wire.to.y);
    if (!from || !to || !from->cb_type || !to->cb_type || wire.from_node < 0 ||
        wire.from_node >= CB_MAX_NODES || wire.to_node < 0 ||
        wire.to_node >= CB_MAX_NODES)
        return false;
    const auto &cb = *from->cb_type;
    const int a = wire.from_node, b = wire.to_node;
    if (from == to)
    {
        switch (wire.from_node_type)
        {
        case fpga::CB_NODE_DST:
            if (wire.to_node_type == fpga::CB_NODE_LOCAL)
                return cb.dst_local.get(a).nodes.testBit(b);
            if (wire.to_node_type == fpga::CB_NODE_JOINT)
                return cb.dst_joint.get(a).nodes.testBit(b);
            if (wire.to_node_type == fpga::CB_NODE_SRC)
                return cb.dst_src.get(a).nodes.testBit(b);
            break;
        case fpga::CB_NODE_LOCAL:
            if (wire.to_node_type == fpga::CB_NODE_LOCAL &&
                cb.local_local.get(a).nodes.testBit(b))
                return true;
            if (wire.to_node_type == fpga::CB_NODE_JOINT &&
                cb.local_joint.get(a).nodes.testBit(b))
                return true;
            if (wire.to_node_type == fpga::CB_NODE_SRC &&
                cb.local_src.get(a).nodes.testBit(b))
                return true;
            break;
        case fpga::CB_NODE_JOINT:
            if (wire.to_node_type == fpga::CB_NODE_LOCAL)
                return cb.joint_local.get(a).nodes.testBit(b);
            if (wire.to_node_type == fpga::CB_NODE_JOINT)
                return cb.joint_joint.get(a).nodes.testBit(b);
            if (wire.to_node_type == fpga::CB_NODE_SRC)
                return cb.joint_src.get(a).nodes.testBit(b);
            break;
        case fpga::CB_NODE_SRC:
            if (wire.to_node_type == fpga::CB_NODE_JOINT)
                return cb.src_joint.get(a).nodes.testBit(b);
            break;
        }

    }

    if (wire.from_node_type == fpga::CB_NODE_SRC &&
        wire.to_node_type == fpga::CB_NODE_DST)
    {
        for (const auto &target : device.resolveJumpTargets(*from, a))
            if (target.tile == to && target.dst_node == b)
                return true;
    }

    if (wire.from_node_type == fpga::CB_NODE_LOCAL)
    {
        for (const auto &target : device.resolveLocalTargets(*from, a))
            if (target.tile == to && target.node_type == wire.to_node_type &&
                target.node == b)
                return true;
    }

    return false;
}

// Route fragments and retained boundaries.
// Called by RouteDesign::collectRouteTasks(), RouteDesign::logRouteTaskDecision(),
// RouteDesign::sinkMoving(), RouteDesign::performMovingRelocation(),
// RouteDesign::preemptLandingTerminal(), RouteDesign::preemptTakeoff(),
// RouteDesign::prepareFanoutBatchTask(), RouteDesign::routeDesign(), RouteDesign::routeDistributedLocalTask(),
// RouteDesign::routeFanoutConnection(), RouteDesign::routeNetTaskImpl(), RouteDesign::routeTaskBatch(),
// RouteDesign::routeTaskIsComplete(), RouteDesign::routeTaskOrFail(),
// RouteDesign::tryCompleteMovingSourcePrefix(), TaskCongestionDiagnostic::reportActiveTasks(),
// TaskCongestionDiagnostic::state(), allIncidentRoutesComplete(), bindingGroundsInTile(),
// bindingHasRoutedSourceExit(),
// countIncompleteRouteBindings(), dumpBasicUnfinishedDiagnosticsLog(), dumpFullRoutingState(), dumpRouteTask(),
// findBoundRoute(), incompleteMovingSourceBindings(), logMalformedRouteTrees(), netHasCompleteRouteExcept(),
// proveConstCanUseOtherWay() and reuseCompletedMovedInput().
bool routeIsComplete(const std::vector<Wire> &route)
{
    return fpga::isRouteComplete(route);
}

// Count Crossbar fragments in a stored route.
// Called by RouteDesign::logRouteTaskDecision(), RouteDesign::routeDesign(),
// RouteDesign::routeFanoutConnection(), RouteDesign::routeNetTaskImpl(), RouteDesign::routeTaskBatch(),
// dumpBasicUnfinishedDiagnosticsLog(), dumpFullRoutingState(), dumpRouteTask() and traceFixedConnection().
size_t routeCrossbarFragments(const std::vector<Wire> *route)
{
    if (!route)
    {
        return 0;
    }

    return std::count_if(route->begin(), route->end(), [](const Wire &wire)
                         { return wire.type == Wire::WIRE_CROSSBAR; });
}

// Count privately owned Crossbar fragments in a stored route.
// Called by RouteDesign::routeFanoutConnection().
size_t routeUnsharedCrossbarFragments(const std::vector<Wire> *route)
{
    if (!route)
    {
        return 0;
    }

    return std::count_if(
        route->begin(), route->end(), [](const Wire &wire)
        { return wire.type == Wire::WIRE_CROSSBAR && !wire.shared; });
}

// Numeric repair may encode the whole completed path as ROUTE_EDGEs (for example a local path through three JOINTs).
// Called by RouteDesign::movingSourceNeedsRelocation(), RouteDesign::routeFanoutConnection(),
// attachSharedDestinationLocalFanout() and bindingHasRoutedSourceExit().
//
// Routing existence is not the same thing as the number of legacy CROSSBAR fragments or Tile jumps.
bool routeHasFabricFragments(const std::vector<Wire> *route)
{
    return route && std::any_of(route->begin(), route->end(),
                                [](const Wire &wire)
                                {
                                    return wire.type == Wire::WIRE_FORK || wire.type == Wire::WIRE_CROSSBAR ||
                                           wire.type == Wire::WIRE_ROUTE_EDGE;
                                });
}

// Recognize both physical steps and a branch attached directly to a leased endpoint.
// Called by bindingHasRoutedSourceExit(), fanout routing and Moving.
// Scanning distinguishes a route from pin records without a fabric connection.
bool samePhysicalFragment(const Wire &left, const Wire &right)
{
    if (left.type != right.type || !sameCoord(left.from, right.from) ||
        !sameCoord(left.to, right.to))
        return false;

    // A typed edge records its physical endpoints separately from compact routing metadata.
    if (left.type == Wire::WIRE_ROUTE_EDGE)
        return left.from_node_type == right.from_node_type && left.from_node == right.from_node &&
               left.to_node_type == right.to_node_type && left.to_node == right.to_node &&
               left.route_jump == right.route_jump;

    if (left.local != right.local)
        return false;

    // Two packed input slots can share the same physical Crossbar LOCAL.
    if (left.type == Wire::WIRE_TILE_PIN && left.local >= 0 &&
        left.endpoint().pin_dir == TILE_PIN_INPUT && right.endpoint().pin_dir == TILE_PIN_INPUT)
        return true;

    // FORK and TRANSIT describe ownership of the same physical hop.
    return (left.pos == right.pos || (left.type == Wire::WIRE_CROSSBAR &&
                                      ((left.pos == 1 && right.pos == 2) ||
                                       (left.pos == 2 && right.pos == 1)))) &&
           left.jump == right.jump && left.route_jump == right.route_jump &&
           left.dst == right.dst && left.joint == right.joint &&
           left.joint2 == right.joint2 &&
           left.from_node_type == right.from_node_type &&
           left.from_node == right.from_node &&
           left.to_node_type == right.to_node_type &&
           left.to_node == right.to_node;
}
// Compare physical step identity across route construction, storage and retry.
// Called by route ownership and shared-prefix helpers, Moving retries and preemption replacement.

// Match one compact JUMP to its ordered local arcs and resolved SRC-to-DST edge.
// Called by samePhysicalPath() when a retrace switches between compact and typed storage.
static bool consumeTypedJump(const Wire &hop, std::span<const Wire> &edges)
{
    if (hop.type != Wire::WIRE_CROSSBAR || hop.jump < 0 || hop.dst < 0 || hop.local < 0)
        return false;
    auto type = hop.pos == route_detail::ROUTE_POS_SOURCE ? CB_NODE_LOCAL : CB_NODE_DST;
    int node = hop.local;
    const auto consume = [&](CBNodeNameType next_type, int next, Coord to, int jump = -1)
    {
        if (edges.empty())
            return false;
        const auto &edge = edges.front();
        if (edge.type != Wire::WIRE_ROUTE_EDGE || edge.from != hop.from || edge.to != to ||
            edge.from_node_type != type || edge.from_node != node ||
            edge.to_node_type != next_type || edge.to_node != next || edge.route_jump != jump)
            return false;
        edges = edges.subspan(1);
        type = next_type;
        node = next;
        return true;
    };
    // Match and advance exactly one directed edge, retaining the resolved JUMP identifier.
    // Called by consumeTypedJump() for each JOINT, SRC and DST in traversal order.
    return (hop.joint2 < 0 || consume(CB_NODE_JOINT, hop.joint2, hop.from)) &&
           (hop.joint < 0 || consume(CB_NODE_JOINT, hop.joint, hop.from)) &&
           consume(CB_NODE_SRC, hop.jump, hop.from) &&
           consume(CB_NODE_DST, hop.dst, hop.to, hop.route_jump);
}

// Compare complete Moving candidates without changing fragment ownership or allocating a second route.
// Called by traceMovingConnectionImpl(), RouteDesign::driverMoving() and case866().
// A compact JUMP can correspond to several directed edges, so the two spans advance independently.
bool samePhysicalPath(std::span<const Wire> left, std::span<const Wire> right)
{
    while (!left.empty() && !right.empty())
    {
        const Wire &a = left.front();
        const Wire &b = right.front();
        if (a.type == b.type)
        {
            if (!samePhysicalFragment(a, b))
                return false;
            left = left.subspan(1);
            right = right.subspan(1);
        }
        else if (consumeTypedJump(a, right))
            left = left.subspan(1);
        else if (consumeTypedJump(b, left))
            right = right.subspan(1);
        else
            return false;
    }
    return left.empty() && right.empty();
}

// Query surviving geometry once per Tile, preserving shared and anchor leases.
// Called by afterTileVisit() and firstTileFragment().
//
// A Tile visit consists of its own routing fragments and any endpoint pin.
bool beginsTileVisit(const Wire &previous, const Wire &current)
{
    return previous.type == Wire::WIRE_FORK ||
           previous.from != current.from || previous.to != current.from;
}

// Keep the non-owning branch reference separate from the first physical Tile visit.
// Called by afterTileVisit() and firstTileFragment().

// Find the first fragment of the Tile visit containing the specified index.
// Called by eraseRouteSuffix(), firstCutTileFragment() and retainedRoutePrefixSize().
size_t firstTileFragment(std::span<const Wire> route, size_t fragment)
{
    if (fragment >= route.size())
        return route.size();
    const size_t boundary = firstRouteMatch(0, fragment, [&](size_t offset)
    {
        const size_t at = fragment - offset;
        return beginsTileVisit(route[at - 1], route[at]);
    });
    return fragment - boundary;
}

// Find the first fragment after the current Tile visit.
// Called by transitCutEnd().
size_t afterTileVisit(std::span<const Wire> route, size_t fragment)
{
    if (fragment >= route.size())
        return route.size();
    return firstRouteMatch(fragment + 1, route.size(), [&](size_t at)
    {
        return beginsTileVisit(route[at - 1], route[at]);
    });
}

// Find the boundary immediately after the route's first Takeoff.
// Called by trimNetRouteToTakeoff().
size_t firstTakeoffEnd(const std::vector<Wire> &route)
{
    const size_t first = firstRouteMatch(0, route.size(), [&](size_t index)
    {
        const Wire &fragment = route[index];
        return fragment.type == Wire::WIRE_CROSSBAR && fragment.jump >= 0 &&
               !sameCoord(fragment.from, fragment.to);
    });
    return first == route.size() ? first : first + 1;
}

// Find the end of a route after excluding trailing Tile pin fragments.
// Called by retainedRoutePrefixSize() and unrouteLastRouteStep().
size_t endWithoutTilePins(const std::vector<Wire> &route)
{
    const size_t pins = firstRouteMatch(0, route.size(), [&](size_t offset)
    {
        return route[route.size() - offset - 1].type != Wire::WIRE_TILE_PIN;
    });
    return route.size() - pins;
}

// Recover the open Tile and node from the tail of a partial route.
// Called by RouteDesign::routeDesign(), dumpContinuationOptionsLog(), dumpTaskLastHopOptions() and extendPartialRoute().
bool partialRouteEndpoint(const std::vector<Wire> &route, Tile *&tile,
                          int &local, std::string &dst_wire)
{
    tile = nullptr;
    local = -1;
    dst_wire.clear();
    for (auto it = route.rbegin(); it != route.rend(); ++it)
    {
        const Wire &fragment = *it;
        if (fragment.type == Wire::WIRE_FORK)
        {
            if (fragment.to_node_type != CB_NODE_DST)
                return false;
            tile = fpga::Device::current().getTile(fragment.to.x, fragment.to.y);
            local = fragment.to_node;
            return tile && local >= 0;
        }
        if (fragment.type == Wire::WIRE_ROUTE_EDGE)
        {
            const int dst = fpga::routeAnchorDst(fragment);
            if (dst < 0)
                continue;
            tile = fpga::Device::current().getTile(fragment.to.x, fragment.to.y);
            local = dst;
            dst_wire = fragment.dst_wire_name;
            return tile != nullptr;
        }

        if (fragment.type != Wire::WIRE_CROSSBAR || fragment.jump < 0)
            continue;

        const Tile *from_tile =
            fpga::Device::current().getTile(fragment.from.x, fragment.from.y);
        if (!from_tile)
        {
            return false;
        }

        if (fragment.dst >= 0)
        {
            Tile *target_tile =
                fpga::Device::current().getTile(fragment.to.x, fragment.to.y);
            if (!target_tile)
            {
                return false;
            }

            tile = target_tile;
            local = fragment.dst;
            dst_wire = fragment.dst_wire_name;
            return true;
        }

        int route_jump =
            fragment.route_jump >= 0 ? fragment.route_jump : fragment.jump;
        fpga::TileJumpTarget target =
            fpga::Device::current().resolveJump(*from_tile, route_jump);
        if (!target.tile || target.dst_node < 0)
        {
            return false;
        }

        tile = target.tile;
        local = target.dst_node;
        dst_wire = target.dst_wire;
        return true;
    }

    return false;
}

// Continue a physical arrival or a retained branch reference.
// Called by extendPartialRoute() and Moving when tracing a detached sink.

bool routeStartsAtFork(const std::vector<Wire> *route)
{
    return route && !route->empty() &&
           (route->front().type == Wire::WIRE_FORK || route->front().shared);
}
// Recognize a branch reference and the expanded format in older captures.
// Called by sinkMoving(), routeFanoutConnection() and hasRetainedFanoutPrefix().

// Test whether a route includes any shared fragments.
// Called by RouteDesign::checkSharedRoutePrefixOwners().
bool routeHasSharedFragments(const std::vector<Wire> *route)
{
    return route && std::any_of(route->begin(), route->end(),
                                [](const Wire &wire) { return wire.shared; });
}

bool routeDebugMatches(const char *env_name, const std::string &text)
{
    const char *value = std::getenv(env_name);
    return value && matchesRouteFilter(value, text);
}
// Select route diagnostics using the current environment setting.
// Called by route design, Moving, Fanout, preemption and placement diagnostics.

// Resolve a typed Crossbar node's physical name for diagnostics.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::routeFanoutConnection(), brutalLocalExitFailure(), backwardJoinPath(),
// dumpContinuationOptionsLog(), dumpFullRoutingState(), dumpRouteFragmentDiagnostics(),
// dumpTargetCandidateSummaryLog(), dumpTaskLastHopOptions(), extendPartialRoute(), logBackwardJoinAttempts(),
// logBackwardJoinState(), logMovedSuffixLeaseAudit(), logTargetTileEntryTable(), srcCandidateOwnersForDump()
// and visualizationNodeName().
std::string nodeDebugName(const Tile &tile, fpga::CBNodeNameType type, int node)
{
    if (!tile.cb_type || node < 0)
    {
        return {};
    }

    const std::string *name = tile.cb_type->nodeName(type, node);
    return name ? *name : std::string{};
}

// Reuse the stored annotation of an ingress DST while building RouteEndpoints hops.
// Called by reverseFastSearchToAnchor(), routeBackwardToTakeoff(), terminalWires() and visitTypedLandingEntries().
fpga::InternedString dstName(const fpga::Tile &tile, int dst)
{
    if (const auto *name = tile.cb_type->internedNodeName(fpga::CB_NODE_DST, dst))
        return *name;
    return {};
}

// Decode the signed horizontal offset in a packed jump.
// No in-tree callers.
int debugJumpDeltaX(int jump)
{
    return debugDecodeSigned4((jump >> 8) & 0xf);
}

// Decode the signed vertical offset in a packed jump.
// No in-tree callers.
int debugJumpDeltaY(int jump)
{
    return debugDecodeSigned4((jump >> 4) & 0xf);
}

// Count the populated node positions in a mask.
// Called by countDeadendBits().
size_t countSetBits(NodeMask value)
{
    size_t count = 0;
    value.for_each_set_bit(
        [&](int)
        {
            ++count;
            return false;
        });
    return count;
}

// Count marked SRC dead ends across the device.
// Called by RouteDesign::routeDesign().
// Each Tile has its own dead-end mask whose population contributes to the total.
size_t countDeadendBits()
{
    size_t count = 0;
    for (const auto &tile : fpga::Device::current().tile_grid)
    {
        count += countSetBits(tile.cb.src_deadend.nodes);
    }

    return count;
}

// Count Tiles containing at least one SRC marked as a dead end.
// Called by RouteDesign::routeDesign().
// Each Tile contributes once if any bit in its own dead-end mask is set.
size_t countDeadendTiles()
{
    size_t count = 0;
    for (const auto &tile : fpga::Device::current().tile_grid)
    {
        count += tile.cb.src_deadend.nodes != NodeMask{};
    }

    return count;
}

} // namespace pnr

namespace pnr
{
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

template<class Visit>
static bool visitRouteEntrances(std::span<const Wire> route, Visit visit)
{
    Coord previous{-1, -1};
    const auto enter = [&](Coord at)
    {
        if (at.x < 0 || at.y < 0 || at == previous)
            return true;
        previous = at;
        return visit(at);
    };
    // Count a continuous run of fragments in one Tile as a single entrance.
    // Called by visitRouteEntrances() at both ends of each wire.
    for (const auto &wire : route)
        if (!enter(wire.from) || !enter(wire.to))
            return false;
    return true;
}
// Visit each consecutive Tile entrance in route order.
// Called by combinatorialRouteVisitsValid() and countReplacementTileVisits().
// A mask cannot distinguish reentry after leaving a Tile from consecutive internal arcs.

bool combinatorialRouteVisitsValid(const std::vector<Wire> &route, unsigned max_visits)
{
    if (!max_visits)
        return route.empty();
    std::unordered_map<uint64_t, unsigned> visits;
    return visitRouteEntrances(route, [&](Coord at)
    {
        const auto key = (uint64_t(uint32_t(at.x)) << 32) | uint32_t(at.y);
        return ++visits[key] <= max_visits;
    });
}
// Validate the visit limit without requiring a loaded Device.
// Called by endpoint joins, Moving, preemption, trace validation and route regressions.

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
    return visitRouteEntrances(route, append);
}
// Count consecutive physical entrances in a retained prefix or tail once.
// Called by searchReplacementPath() for the prefix and proveTransitReturn() for the tail.
// Counting a new entrance requires the preceding fragment's last Crossbar.

} // namespace pnr
