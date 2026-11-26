#include "RouteHelpers.h"

#include "Device.h"
#include "Docking.h"
#include "NetDesignatorIndex.h"
#include "RouteMoving.h"
#include "RouteSource.h"
#include "Tile.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <unordered_map>

using namespace fpga;

NodeMask fpga::congestionNodeMask(const CBState &state, CBNodeNameType type)
{
    switch (type)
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
        return {};
    }

}

namespace pnr
{
namespace
{

std::unordered_map<rtl::Module *, rtl::NetDesignatorIndex> module_net_designators;

bool anyDstCanReachLocal(const fpga::CBType &cb_type, int local)
{
    if (local < 0 || local >= CB_MAX_NODES)
    {
        return false;
    }

    return cb_type.dsts_reaching_local.get(local).jump != NodeMask{};
}

// Dedicated input relays need not have an incoming DST in the endpoint CB.
// Only recognize an actual LOCAL entry here; an isolated JOINT is insufficient.
bool hasLocalInputEntry(const fpga::CBType &cb, int pin)
{
    for (const auto &[local, row] : cb.local_local.values)
        if (row.local.testBit(pin))
            return true;
    const NodeMask last = cb.local_reachable_joints.get(pin).joint;
    for (const auto &[local, row] : cb.local_joint.values)
    {
        if ((row.joint & last) != NodeMask{})
            return true;
        if (row.joint.for_each_set_bit(
                [&](int joint)
                {
                    return (cb.joint_joint.get(joint).joint & last) !=
                           NodeMask{};
                }))
            return true;
    }

    return false;
}

int debugDecodeSigned4(int value)
{
    value &= 0xf;
    return (value & 0x8) ? value - 16 : value;
}

bool pinDirectionMatches(const fpga::Pin &pin, fpga::TilePinNameType direction)
{
    return pin.direction == fpga::Pin::PIN_INOUT ||
           (direction == fpga::TILE_PIN_INPUT &&
            pin.direction == fpga::Pin::PIN_INPUT) ||
           (direction == fpga::TILE_PIN_OUTPUT &&
            pin.direction == fpga::Pin::PIN_OUTPUT);
}

std::string portStem(std::string name)
{
    while (!name.empty() &&
           std::isdigit(static_cast<unsigned char>(name.back())))
    {
        name.pop_back();
    }

    return name;
}

bool compatiblePort(const std::string &logical, const std::string &physical)
{
    return logical == physical ||
           (!logical.empty() && portStem(logical) == portStem(physical));
}

} // namespace

// Net, binding and instance lookups.
rtl::Module *parentModule(rtl::Inst &inst)
{
    if (!inst.cell_ref.peer || !inst.cell_ref->module_ref.peer)
    {
        return nullptr;
    }

    return inst.cell_ref->module_ref->parent_ref.peer;
}

rtl::Module *topModule(const rtl::Inst &top)
{
    return top.cell_ref.peer ? top.cell_ref.peer->module_ref.peer : nullptr;
}

// Resolve a placed instance port to a stable net endpoint reference.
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

// Discard module indexes before a new routing transaction can edit existing
// net identities; passthrough appends are indexed incrementally within a run.
void resetModuleNetDesignatorIndex()
{
    module_net_designators.clear();
}

// Look up the distributed net in the same append-aware module index.
rtl::Net *findIndexedDistributedConstantNet(rtl::Module &module, bool one)
{
    return module_net_designators[&module].findDistributedConstant(module, one);
}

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

const std::vector<Wire> *
findBoundRoute(const rtl::Net *net, const rtl::Inst *from, const rtl::Inst *to,
               const std::string &from_port, const std::string &to_port,
               const std::string &route_name)
{
    return findBoundRoute(
        const_cast<rtl::Net *>(net), const_cast<rtl::Inst *>(from),
        const_cast<rtl::Inst *>(to), from_port, to_port, route_name);
}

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

bool netBindingIsVoid(const rtl::Net &net, const rtl::NetRouteBinding &binding)
{
    return netEndpointIsVoid(net, binding.to, binding.to_port);
}

// Compare canonical physical driver pins rather than logical net aliases.
// Missing endpoints never form a valid shared source tree.
bool samePhysicalSource(const rtl::Inst *left, const std::string &left_port,
                        const rtl::Inst *right, const std::string &right_port)
{
    return rtl::sameRouteSource(left, left_port, right, right_port);
}

std::string stableInstName(rtl::Inst *inst)
{
    return inst ? inst->makeName(std::numeric_limits<size_t>::max())
                : std::string{};
}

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

bool bindingHasRoutedSourceExit(const rtl::NetRouteBinding &binding)
{
    if (!binding.owner || binding.route_index >= binding.owner->wires.size())
    {
        return false;
    }

    const std::vector<Wire> &route = binding.owner->wires[binding.route_index];
    return routeIsComplete(route) && routeHasFabricFragments(&route);
}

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
bool sameCoord(const Coord &a, const Coord &b)
{
    return a.x == b.x && a.y == b.y;
}

int routeDistance(const Coord &a, const Coord &b)
{
    return std::abs(a.x - b.x) + std::abs(a.y - b.y);
}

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

bool isIOBEndpoint(const rtl::Inst &inst)
{
    return inst.cell_ref.peer && (inst.cell_ref.peer->type == "IBUF" ||
                                  inst.cell_ref.peer->type == "OBUF");
}

bool isIoBuffer(const rtl::Inst &inst,
                const std::multimap<std::string, std::string> &buffer_ports)
{
    return buffer_ports.find(inst.cell_ref.peer->type) != buffer_ports.end();
}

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

bool isConcreteRouteTile(const Tile &tile)
{
    return tile.cb_type != nullptr;
}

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
            return hasLocalInputEntry(*tile.cb_type, local);
        });
}

bool isRoutableOutputLocal(const Tile &tile, int local)
{
    return tile.cb_type &&
           pnr::Docking::srcNodes(*(tile.cb_type), fpga::CB_NODE_LOCAL, local) != nullptr;
}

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

NodeMask incomingDstMaskForRouteTile(Tile &tile)
{
    fpga::Device &device = fpga::Device::current();
    Tile *route_tile = device.routeTile(tile);
    return route_tile ? route_tile->incoming_dst_nodes : NodeMask{};
}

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
            if ((tile.cb_type->dsts_reaching_local.get(local).jump &
                 incoming_dsts) != NodeMask{})
            {
                reachable = true;
                return true;
            }

            if (hasLocalInputEntry(*tile.cb_type, local))
            {
                reachable = true;
                return true;
            }

            return false;
        });
    return reachable;
}

// Reject a packed endpoint only when every physical terminal path consumes a
// joint already required by another input in the same route tile.
bool targetPinsHaveUnreservedEntryPath(Tile &tile, NodeMask pin_nodes,
                                       NodeMask reserved_joints)
{
    if (!tile.cb_type || pin_nodes == NodeMask{})
    {
        return false;
    }

    bool restrict_to_physical_dsts = tile.incoming_dst_nodes != NodeMask{};
    return pin_nodes.for_each_set_bit(
        [&](int pin)
        {
            for (const CBType::TerminalEntry &entry :
                 pnr::Docking::terminalEntries(*(tile.cb_type), pin))
            {
                if (restrict_to_physical_dsts &&
                    !tile.incoming_dst_nodes.testBit(entry.dst))
                {
                    continue;
                }

                if (pnr::terminalEntryAvoidsReservedJoints(
                        entry.joint, entry.joint2, reserved_joints))
                {
                    return true;
                }

            }

            return false;
        });
}

bool bindingFromTile(const rtl::NetRouteBinding &binding, const Tile &tile)
{
    return binding.from && binding.from->tile.peer &&
           pnr::endpointRouteTileMatches(binding.from->tile->coord,
                                         binding.from->tile->cb_coord,
                                         tile.coord);
}

bool bindingToTile(const rtl::NetRouteBinding &binding, const Tile &tile)
{
    return binding.to && binding.to->tile.peer &&
           pnr::endpointRouteTileMatches(
               binding.to->tile->coord, binding.to->tile->cb_coord, tile.coord);
}

bool bindingGroundsInTile(rtl::NetRouteBinding &binding, const Tile &tile)
{
    std::vector<Wire> *route = fpga::routeBindingStorage(binding);
    return pnr::groundingOwnerProtectsEndpoint(
        bindingToTile(binding, tile), route && routeIsComplete(*route));
}

// A resource Tile and its mapped routing CB identify the same destination.
bool isDestinationRouteTile(const fpga::Tile &landing, fpga::Coord destination)
{
    if (landing.coord == destination)
        return true;
    const auto *resource =
        fpga::Device::current().getTile(destination.x, destination.y);
    return resource && resource->cb_coord == landing.coord;
}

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

bool offsetMatchesDirection(int dx, int dy, int direction)
{
    if (dx == 0 && dy == 0)
    {
        return direction < 0;
    }

    return directionIndexForDelta(dx, dy) == direction;
}

bool inDockWindow(const fpga::Coord &coord, const fpga::Coord &target,
                  int radius)
{
    return std::abs(coord.x - target.x) <= radius &&
           std::abs(coord.y - target.y) <= radius;
}

bool canLeaseIn(const fpga::CBState &cb, int dst, int local, int joint,
                int joint2)
{
    if (cb.dst_busy.jump.testBit(dst) || cb.local_busy.local.testBit(local) ||
        (joint >= 0 && cb.joint_busy.jump.testBit(joint)) ||
        (joint2 >= 0 && cb.joint_busy.jump.testBit(joint2)))
    {
        return false;
    }

    return true;
}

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
                return cb.dst_local.get(a).local.testBit(b);
            if (wire.to_node_type == fpga::CB_NODE_JOINT)
                return cb.dst_joint.get(a).joint.testBit(b);
            if (wire.to_node_type == fpga::CB_NODE_SRC)
                return cb.dst_src.get(a).jump.testBit(b);
            break;
        case fpga::CB_NODE_LOCAL:
            if (wire.to_node_type == fpga::CB_NODE_LOCAL &&
                cb.local_local.get(a).local.testBit(b))
                return true;
            if (wire.to_node_type == fpga::CB_NODE_JOINT &&
                cb.local_joint.get(a).joint.testBit(b))
                return true;
            if (wire.to_node_type == fpga::CB_NODE_SRC &&
                cb.local_src.get(a).jump.testBit(b))
                return true;
            break;
        case fpga::CB_NODE_JOINT:
            if (wire.to_node_type == fpga::CB_NODE_LOCAL)
                return cb.joint_local.get(a).local.testBit(b);
            if (wire.to_node_type == fpga::CB_NODE_JOINT)
                return cb.joint_joint.get(a).joint.testBit(b);
            if (wire.to_node_type == fpga::CB_NODE_SRC)
                return cb.joint_src.get(a).jump.testBit(b);
            break;
        case fpga::CB_NODE_SRC:
            if (wire.to_node_type == fpga::CB_NODE_JOINT)
                return cb.src_joint.get(a).joint.testBit(b);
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
bool routeIsComplete(const std::vector<Wire> &route)
{
    return fpga::isRouteComplete(route);
}

size_t routeCrossbarFragments(const std::vector<Wire> *route)
{
    if (!route)
    {
        return 0;
    }

    return std::count_if(route->begin(), route->end(), [](const Wire &wire)
                         { return wire.type == Wire::WIRE_CROSSBAR; });
}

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

// Numeric repair may encode the whole completed path as ROUTE_EDGEs (for
// example a local path through three JOINTs). Routing existence is not the
// same thing as the number of legacy CROSSBAR fragments or Tile jumps.
bool routeHasFabricFragments(const std::vector<Wire> *route)
{
    return route && std::any_of(route->begin(), route->end(),
                                [](const Wire &wire)
                                {
                                    return wire.type == Wire::WIRE_CROSSBAR ||
                                           wire.type == Wire::WIRE_ROUTE_EDGE;
                                });
}

// Compare only routed resource identity; ownership and annotation fields may
// differ. FORK and TRANSIT both consume a DST at the same physical hop;
// their distinct pos values describe ownership, not different connectivity.
bool samePhysicalFragment(const Wire &left, const Wire &right)
{
    return left.type == right.type && sameCoord(left.from, right.from) &&
           sameCoord(left.to, right.to) && left.local == right.local &&
           (left.pos == right.pos || (left.type == Wire::WIRE_CROSSBAR &&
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

// Query surviving geometry once per Tile, preserving shared and landing leases.
// A Tile visit consists of its own routing fragments and any endpoint pin.
bool beginsTileVisit(const Wire &previous, const Wire &current)
{
    return previous.type == Wire::WIRE_GAP || current.type == Wire::WIRE_GAP ||
           previous.from != current.from || previous.to != current.from;
}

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

size_t afterTileVisit(std::span<const Wire> route, size_t fragment)
{
    if (fragment >= route.size())
        return route.size();
    return firstRouteMatch(fragment + 1, route.size(), [&](size_t at)
    {
        return beginsTileVisit(route[at - 1], route[at]);
    });
}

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

size_t endWithoutTilePins(const std::vector<Wire> &route)
{
    const size_t pins = firstRouteMatch(0, route.size(), [&](size_t offset)
    {
        return route[route.size() - offset - 1].type != Wire::WIRE_TILE_PIN;
    });
    return route.size() - pins;
}

bool partialRouteEndpoint(const std::vector<Wire> &route, Tile *&tile,
                          int &local, std::string &dst_wire)
{
    tile = nullptr;
    local = -1;
    dst_wire.clear();
    for (auto it = route.rbegin(); it != route.rend(); ++it)
    {
        const Wire &fragment = *it;
        if (fragment.type == Wire::WIRE_GAP)
            return false;
        if (fragment.type == Wire::WIRE_ROUTE_EDGE)
        {
            const int dst = fpga::routeLandingDst(fragment);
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

bool routeHasSharedPrefix(rtl::NetRouteBinding &binding)
{
    std::vector<Wire> *route = fpga::routeBindingStorage(binding);
    return route && !route->empty() && route->front().shared;
}

bool routeStartsWithSharedPrefix(const std::vector<Wire> *route)
{
    return route && !route->empty() && route->front().shared;
}

bool routeHasSharedBranchSuffix(const std::vector<Wire> *route)
{
    if (!routeStartsWithSharedPrefix(route))
    {
        return false;
    }

    for (const Wire &fragment : *route)
    {
        if (!fragment.shared)
        {
            return true;
        }

    }

    return false;
}

bool routeHasSharedFragments(const std::vector<Wire> *route)
{
    return route && std::any_of(route->begin(), route->end(),
                                [](const Wire &wire) { return wire.shared; });
}

// Diagnostic names and counts.
bool routeDebugMatches(const char *env_name, const std::string &text)
{
    const char *value = std::getenv(env_name);
    if (!value || !*value)
    {
        return false;
    }

    std::string_view filters{value};
    if (filters == "*")
    {
        return true;
    }

    while (!filters.empty())
    {
        size_t separator = filters.find_first_of(";\n");
        std::string_view filter = filters.substr(0, separator);
        if (!filter.empty() && text.find(filter) != std::string::npos)
        {
            return true;
        }

        if (separator == std::string_view::npos)
        {
            break;
        }

        filters.remove_prefix(separator + 1);
    }

    return false;
}

std::string nodeDebugName(const Tile &tile, fpga::CBNodeNameType type, int node)
{
    if (!tile.cb_type || node < 0)
    {
        return {};
    }

    const std::string *name = tile.cb_type->nodeName(type, node);
    return name ? *name : std::string{};
}

fpga::InternedString dstName(const fpga::Tile &tile, int dst)
{
    if (const auto *name = tile.cb_type->nodeName(fpga::CB_NODE_DST, dst))
        return *name;
    return {};
}

int debugJumpDeltaX(int jump)
{
    return debugDecodeSigned4((jump >> 8) & 0xf);
}

int debugJumpDeltaY(int jump)
{
    return debugDecodeSigned4((jump >> 4) & 0xf);
}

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

size_t countDeadendBits()
{
    size_t count = 0;
    for (const auto &tile : fpga::Device::current().tile_grid)
    {
        count += countSetBits(tile.cb.src_deadend.jump);
    }

    return count;
}

size_t countDeadendTiles()
{
    size_t count = 0;
    for (const auto &tile : fpga::Device::current().tile_grid)
    {
        count += tile.cb.src_deadend.jump != NodeMask{};
    }

    return count;
}

} // namespace pnr
