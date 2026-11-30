#include "Mesh.h"
#include "RouteTaskTiming.h"

namespace routing_engines
{

void case732()
{
    Mesh mesh;
    const Coord source{1, 4}, landing{3, 4}, relay{6, 4}, sink{8, 4}, peer{2, 7};
    auto task = connection(mesh, source, sink);
    const auto expected = mesh.line({source, landing, relay, sink});
    const auto victim = occupyJump(mesh, expected[1]);
    auto &sibling = mesh.cell(peer, "sibling", {{"I0", false}});
    mesh.net(*task.from, "O", sibling, "I0", "request");
    const auto trunk = mesh.task(*task.net, *task.from, sibling);
    const auto trunk_path = mesh.line({source, peer});
    mesh.finalize();
    mesh.store(trunk, trunk_path);
    task.fanout = true;
    task.attempt = 1;

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_todo.push_back(task);
    pnr::MovingStageState<Task> moving;
    int low_progress = 0;
    std::array<pnr::route_detail::RouteStageReport, 6> reports{};
    router.performMovingRelocation(moving, low_progress, reports, [](const char *) {});

    require(router.routeTaskIsComplete(task) && router.route_todo.empty(),
            "Moving scheduler failed before its placed Fanout recovery");
    require(task.from->coord == source && task.to->coord == sink && !router.moving_focus_inst,
            "placed recovery changed an endpoint or opened a new placement focus");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(trunk), trunk_path);
    expectPath(mesh.route(victim.task), victim.bypass);
    require(router.pending_route_todo.empty() && router.repair_restart_todo.empty(),
            "the requester left its transit victim queued");
    mesh.audit();
}
// Recover a placed Fanout from the scheduler after destination relocation runs out of places.
// Called by runRoutingEngineRegression() for 7.32_moving_scheduler_recovers_placed_fanout.

} // namespace routing_engines
