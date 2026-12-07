#include "Mesh.h"

namespace routing_engines
{

void case830()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord original{6, 4}, sink_tile{4, 4};
    constexpr int relay = 61;

    auto &driver = mesh.cell(original, "driver", {{"O", true}}, true);
    mesh.packable(sink_tile);
    auto &resource = mesh.tile(sink_tile);
    resource.tile_type->elements.push_back({.name = "register", .type = ELEMENT_FD});
    resource.tile_type->pin_map.nodes[{"FDRE", "CE", 0}].setBit(input_local);
    auto &sink = mesh.cell(sink_tile, "held_sink", {{"CE", false}}, true, "FDRE", 0);
    auto &net = mesh.net(driver, "O", sink, "CE", "held_input");
    auto task = mesh.task(net, driver, sink, "CE");

    mesh.arc(sink_tile, CB_NODE_LOCAL, output_local, CB_NODE_JOINT, relay);
    mesh.arc(sink_tile, CB_NODE_JOINT, relay, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    pnr::RouteDesign::MovingConnectionFailure parent;
    std::string reason;
    const bool complete = mesh.router.routeWithDriverMoving(
        task, nullptr, &reason, nullptr, nullptr, nullptr, &parent);
    require(complete, reason);
    require(driver.coord == sink_tile && sink.coord == sink_tile && sink.pos == 0,
            "Moving did not place the driver beside the held sink");
    const auto &route = mesh.route(task);
    expectPath(route, {mesh.pin(sink_tile, input_local, false)});
    require(route.size() == 4 && route.front().local == output_local &&
                route[1].from_node_type == CB_NODE_LOCAL && route[1].from_node == output_local &&
                route[1].to_node_type == CB_NODE_JOINT && route[1].to_node == relay &&
                route[2].from_node_type == CB_NODE_JOINT && route[2].from_node == relay &&
                route[2].to_node_type == CB_NODE_LOCAL && route[2].to_node == input_local,
            "Moving did not lease the exact LOCAL to JOINT to LOCAL path");
    require(!parent.task && mesh.router.pending_route_todo.empty(),
            "Moving left unfinished work after the local connection");
    mesh.audit();
}
// Check nested driver relocation through a free local path in the held sink's Crossbar.
// Called by runRoutingEngineRegression() for 8.30_moving_places_driver_on_sink_crossbar.

} // namespace routing_engines
