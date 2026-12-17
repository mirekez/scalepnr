#include "Mesh.h"
#include "RouteTaskObserver.h"
#include "on_return.h"

#include <utility>

namespace routing_engines
{

static void checkPlacedOutputRecovery()
{
    Mesh mesh;
    const Coord source{1, 4}, anchor{3, 4}, relay{6, 4}, sink{8, 4}, stable{1, 6};
    auto &driver = mesh.cell(source, "moved_driver", {{"I0", false}, {"O", true}});
    auto &output_load = mesh.cell(sink, "output_load", {{"I0", false}});
    auto &parent_driver = mesh.cell(stable, "moving_input_driver", {{"O", true}});
    auto &parent_net = mesh.net(parent_driver, "O", driver, "I0", "moving_input");
    auto &net = mesh.net(driver, "O", output_load, "I0", "moved_output");
    const auto parent = mesh.task(parent_net, parent_driver, driver);
    auto output = mesh.task(net, driver, output_load);

    const auto parent_route = mesh.line({stable, source}, output_local, input_local, 1);
    const auto expected = mesh.line({source, anchor, relay, sink});
    mesh.store(parent, parent_route);
    const auto victim = occupyJump(mesh, expected[1]);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    std::vector<Task> outputs{output};
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    pnr::RouteDesign::ActiveRouteRequest enclosing_move(router, parent, true);
    using pnr::route_detail::RouteTaskObserver;
    unsigned placed_attempts = 0;
    bool tried_move = false;
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (!entering || task.to != &output_load)
            return;
        placed_attempts += operation == "routeNetTask";
        tried_move |= operation == "moveSinkAndReconnect";
    };
    // Count placed searches and detect a recursive move even if it restores the original coordinates.
    // Called by TaskCongestionDiagnostic during checkPlacedOutputRecovery().
    const RouteTaskObserver::Callback callback(observe);
    const auto old = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = old; });
    const bool complete = router.rerouteMovedOutputs(outputs, &reason, failure);
    require(complete, reason);
    require(placed_attempts == 1 && !tried_move,
            "the displaced output must use its occupied Takeoff before attempting to relocate its sink");
    require(enclosing_move.finish(true) && !failure.task &&
                driver.coord == source && output_load.coord == sink,
            "output recovery failed or disturbed the existing placement");
    expectPath(mesh.route(output), expected);
    expectPath(mesh.route(parent), parent_route);
    expectPath(mesh.route(victim.task), victim.bypass);
    mesh.audit();
}
// Verify that a displaced output uses its occupied Takeoff before moving the sink.
// Called by case727().

static void checkNearbyOutputSeedsTree()
{
    Mesh mesh;
    constexpr Coord source{1, 4}, nearby{3, 4}, relay{6, 4}, distant{8, 4};
    auto request = connection(mesh, source, distant);
    auto &nearby_load = mesh.cell(nearby, "nearby_load", {{"I0", false}});
    mesh.net(*request.from, "O", nearby_load, "I0", "request");
    const auto nearby_task = mesh.task(*request.net, *request.from, nearby_load);
    const auto nearby_path = mesh.line({source, nearby});
    Route distant_path{nearby_path[0], nearby_path[1], mesh.jump(nearby, relay, anchor_node),
                       mesh.jump(relay, distant, anchor_node)};
    mesh.ground(distant_path, distant, anchor_node);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    std::vector<Task> outputs{request, nearby_task};
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    require(router.rerouteMovedOutputs(outputs, &reason, failure), reason);
    expectPath(mesh.route(nearby_task), nearby_path);
    expectPath(mesh.route(request), distant_path);
    require(mesh.route(request).front().type == fpga::Wire::WIRE_FORK &&
            mesh.route(nearby_task).front().type != fpga::Wire::WIRE_FORK,
            "the distant output established the trunk before the nearby output");
    require(!failure.task && router.pending_route_todo.empty(),
            "moving outputs did not finish in the active call");
    mesh.audit();
}
// Establish the moved driver's route at its nearest sink before tracing farther outputs.
// Called by case727() with the distant sink first in the input vector.

void case727()
{
    checkPlacedOutputRecovery();
    checkNearbyOutputSeedsTree();
}
// Verify placed recovery and the order of reconnecting outputs on a moved driver.
// Called by runRoutingEngineRegression() for 7.27_moving_recovers_displaced_output_in_place.

} // namespace routing_engines
