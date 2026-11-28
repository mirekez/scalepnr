#include "Mesh.h"
#include "RouteTaskTiming.h"

namespace routing_engines
{

void case76()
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
    router.moving_deferred_todo.push_back(task);
    pnr::MovingStageState<Task> moving;
    std::array<pnr::route_detail::RouteStageReport, 6> reports{};
    int low_progress = 0;
    router.performMovingRelocation(moving, low_progress, reports, [](const char *) {});
    require(load.coord == placed && router.route_todo.size() == 1,
            "Moving relocated an untouched branch whose placed sink was reachable");
    require(router.routeTaskOrFail(router.route_todo.front(), "Moving destinations", 80, true, true),
            "whole-task routing could not complete the deferred connection");
    require(load.coord == placed && router.routeTaskIsComplete(task),
            "the branch did not finish at the original sink");
    expectPath(mesh.route(trunk), trunk_path);
    mesh.audit();
}
// Verify a pending Fanout gets its first attempt at the existing sink after stage handoff.
// Called by runRoutingEngineRegression for 7.6_unattempted_fanout_at_placed_sink.

} // namespace routing_engines
