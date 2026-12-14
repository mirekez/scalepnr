#include "Mesh.h"

namespace routing_engines
{

void case755()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{2, 4}, old_sink{8, 4}, new_sink{5, 4};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(old_sink, "receiver", {{"I0", false}}, true);
    driver.outline.fixed = true;
    mesh.packable(new_sink);
    auto &net = mesh.net(driver, "O", sink, "I0", "moving_typed_takeoff");
    auto task = mesh.task(net, driver, sink);

    constexpr int unused_local = 180;
    constexpr int first_joint = 41, second_joint = 42, third_joint = 43;
    auto jump = mesh.jump(source, new_sink, unused_local, landing_node, 0, true);
    mesh.arc(source, CB_NODE_LOCAL, output_local, CB_NODE_JOINT, first_joint);
    mesh.arc(source, CB_NODE_JOINT, first_joint, CB_NODE_JOINT, second_joint);
    mesh.arc(source, CB_NODE_JOINT, second_joint, CB_NODE_JOINT, third_joint);
    mesh.arc(source, CB_NODE_JOINT, third_joint, CB_NODE_SRC, jump.jump);
    Route expected{mesh.pin(source, output_local, true), jump};
    mesh.ground(expected, new_sink, landing_node);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    std::string reason;
    const bool complete = router.moveSinkAndReconnect(task, nullptr, &task, &reason);
    require(complete, reason);
    require(router.routeTaskIsComplete(task) && driver.coord == source && sink.coord == new_sink,
            "Moving did not install the connection at the new sink placement");
    const auto &route = mesh.route(task);
    require(route.size() > 2 && route.front().type == Wire::WIRE_TILE_PIN &&
            route.front().local == output_local &&
            route[1].type == Wire::WIRE_ROUTE_EDGE && route[1].from_node == output_local &&
            route[1].to_node_type == CB_NODE_JOINT && route[1].to_node == first_joint,
            "the typed Takeoff does not start at the mapped output pin");
    expectPath(route, expected);
    mesh.audit();
}
// Exercise Moving's typed Takeoff from a driver LOCAL through three JOINTs.
// Called by runRoutingEngineRegression() for 7.55_moving_leases_typed_driver_takeoff.

} // namespace routing_engines
