#include "Mesh.h"
#include "RouteTaskTiming.h"

namespace routing_engines
{

// Exercise a first in-place Fanout attempt from the active Moving stage.
// Called by case76().
static void routeQueuedFanout()
{
    Mesh mesh;
    const Coord source{0, 3}, branch{2, 3}, sibling{2, 6};
    const Coord nearby{4, 3}, placed{6, 3};
    auto trunk = connection(mesh, source, sibling);
    auto trunk_path = mesh.line({source, branch, sibling});
    mesh.store(trunk, trunk_path);
    auto &load = mesh.cell(placed, "placed_sink", {{"I0", false}}, true);
    auto &net = mesh.net(*trunk.from, "O", load, "I0", "deferred");
    auto task = mesh.task(net, *trunk.from, load);
    task.fanout = true;
    mesh.packable(nearby);
    Route branch_path{mesh.jump(branch, nearby, landing_node)};
    mesh.ground(branch_path, nearby, landing_node);
    Route placed_path{mesh.jump(nearby, placed, landing_node)};
    mesh.ground(placed_path, placed, landing_node);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_todo.push_back(task);
    pnr::MovingStageState<Task> moving;
    std::array<pnr::route_detail::RouteStageReport, 6> reports{};
    router.routeMovingConnections(moving, reports);
    require(router.route_todo.empty() && router.pending_route_todo.empty(),
            "Moving parked an unattempted Fanout before its placed search");
    require(load.coord == placed && router.routeTaskIsComplete(task),
            "the branch did not finish at the original sink");
    expectPath(mesh.route(trunk), trunk_path);
    mesh.audit();
}

// Verify that an unattempted Fanout connects at the existing sink.
// Called by runRoutingEngineRegression() for 7.6_unattempted_fanout_at_placed_sink.
void case76()
{
    routeQueuedFanout();
}

} // namespace routing_engines
