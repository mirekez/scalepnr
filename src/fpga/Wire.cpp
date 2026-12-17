#include "Wire.h"
#include "TileType.h"

#include <algorithm>

using namespace fpga;

void Wire::setEndpoint(WireEndpoint endpoint)
{
    if (endpoint.resource == Coord{} && endpoint.resource_node == -1 &&
        endpoint.cell_type.empty() && endpoint.port.empty())
    {
        if (endpoint.pin_dir == -1)
        {
            pin_endpoint.reset();
            return;
        }

        // RouteEndpoints can identify a pin's direction before assigning a resource.
        if (endpoint.pin_dir == TILE_PIN_INPUT || endpoint.pin_dir == TILE_PIN_OUTPUT)
        {
            static const auto input = std::make_shared<const WireEndpoint>(
                WireEndpoint{.pin_dir = TILE_PIN_INPUT});
            static const auto output = std::make_shared<const WireEndpoint>(
                WireEndpoint{.pin_dir = TILE_PIN_OUTPUT});
            pin_endpoint = endpoint.pin_dir == TILE_PIN_INPUT ? input : output;
            return;
        }

    }

    pin_endpoint = std::make_shared<const WireEndpoint>(std::move(endpoint));
}

void Wire::setPinDirection(int direction)
{
    if (endpoint().pin_dir != direction)
    {
        WireEndpoint updated = endpoint();
        updated.pin_dir = direction;
        setEndpoint(std::move(updated));
    }

}

void Wire::assign(rtl::Net *net)
{
    PNR_ASSERT(net->wire.peer == nullptr,
               "assigning wire {}:{}-{}:{} to already assigned net {}", from.x,
               from.y, to.x, to.y, net->makeName());
    net->wire.set(static_cast<Referable<Wire> *>(this));
}

bool fpga::isRouteComplete(const std::vector<Wire> &route)
{
    if (route.empty() || route.back().type != Wire::WIRE_TILE_PIN)
    {
        return false;
    }

    if (route.front().type == Wire::WIRE_FORK && route.size() >= 2)
        return true;

    bool has_crossbar = false;
    size_t tile_pin_count = 0;
    Coord endpoint_coord{-1, -1};
    bool has_endpoint = false;
    bool distinct_endpoints = false;
    for (const Wire &fragment : route)
    {
        if (fragment.type == Wire::WIRE_CROSSBAR ||
            fragment.type == Wire::WIRE_ROUTE_EDGE)
        {
            has_crossbar = true;
            continue;
        }

        if (fragment.type != Wire::WIRE_TILE_PIN)
        {
            continue;
        }

        ++tile_pin_count;
        Coord resource = fragment.endpoint().resource;
        Coord coord = resource.x >= 0 && resource.y >= 0
                          ? resource
                          : fragment.to;
        if (!has_endpoint)
        {
            endpoint_coord = coord;
            has_endpoint = true;
        }

        else if (endpoint_coord.x != coord.x || endpoint_coord.y != coord.y)
        {
            distinct_endpoints = true;
        }

    }

    return has_crossbar || (!distinct_endpoints && tile_pin_count >= 2);
}
// Recognize a finished driver path or a branch from a retained fork to a sink.
// Called by router completion checks, export, diagnostics and routeState().
// Pin coordinates and the order of physical steps distinguish incomplete paths.

fpga::RouteState fpga::routeState(const std::vector<Wire> &route)
{
    return route.empty()            ? RouteState::Unrouted
           : isRouteComplete(route) ? RouteState::Routed
                                    : RouteState::PartiallyRouted;
}

int fpga::routeAnchorDst(const Wire &wire)
{
    if (wire.from == wire.to)
        return -1;
    if (wire.type == Wire::WIRE_CROSSBAR && wire.jump >= 0)
        return wire.dst;
    if (wire.type == Wire::WIRE_ROUTE_EDGE && wire.to_node_type == CB_NODE_DST)
        return wire.to_node;
    return -1;
}

std::vector<Wire> *fpga::routeBindingStorage(rtl::NetRouteBinding &binding)
{
    if (!binding.owner || binding.route_index >= binding.owner->wires.size())
    {
        return nullptr;
    }

    return &binding.owner->wires[binding.route_index];
}
