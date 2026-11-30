#include "Mesh.h"

namespace routing_engines
{

void case727()
{
    Mesh mesh;
    const Coord source{1, 4}, landing{3, 4}, relay{6, 4}, sink{8, 4}, stable{1, 6};
    auto &driver = mesh.cell(source, "moved_driver", {{"I0", false}, {"O", true}});
    auto &output_load = mesh.cell(sink, "output_load", {{"I0", false}});
    auto &parent_driver = mesh.cell(stable, "moving_input_driver", {{"O", true}});
    auto &parent_net = mesh.net(parent_driver, "O", driver, "I0", "moving_input");
    auto &net = mesh.net(driver, "O", output_load, "I0", "moved_output");
    const auto parent = mesh.task(parent_net, parent_driver, driver);
    auto output = mesh.task(net, driver, output_load);

    const auto parent_route = mesh.line({stable, source}, output_local, input_local, 1);
    const auto expected = mesh.line({source, landing, relay, sink});
    mesh.store(parent, parent_route);
    const auto victim = occupyJump(mesh, expected[1]);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    std::vector<Task> outputs{output};
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    pnr::RouteDesign::BlockingRouteRepair enclosing_move(router, parent, true);
    const bool complete = router.rerouteMovedOutputs(outputs, &reason, failure);
    require(complete, reason);
    require(enclosing_move.finish(true) && !failure.task &&
                driver.coord == source && output_load.coord == sink,
            "output recovery failed or disturbed the existing placement");
    expectPath(mesh.route(output), expected);
    expectPath(mesh.route(parent), parent_route);
    expectPath(mesh.route(victim.task), victim.bypass);
    mesh.audit();
}
// Reconnect a relocated driver's output once the downstream Moving search runs out of placements.
// Called by runRoutingEngineRegression() for 7.27_moving_recovers_displaced_output_in_place.

} // namespace routing_engines
