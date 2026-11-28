#include "Mesh.h"
#include "RouteTaskTiming.h"

namespace routing_engines
{

// Rebuild an occupied Takeoff for a net returned by blocking Repair.
// Called by case78() for both Moving destination queues.
static void restoreTakeoff(bool deferred)
{
    Mesh mesh;
    const Coord source{2, 4}, sink{7, 4};
    auto task = connection(mesh, source, sink);
    const auto original = mesh.line({source, {4, 4}, sink});
    mesh.store(task, original);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_preemption_enabled = true;
    router.unrouteFailedRepair(*task.net);
    const auto transit = occupyJump(mesh, original[1]);
    mesh.finalize();
    require(router.movingSourceNeedsRelocation(task), "fixture must require a new Takeoff");
    require(router.pending_route_todo.size() == 1 && mesh.route(task).empty(),
            "failed Repair must return an ordinary task with empty route storage");

    auto &queue = deferred ? router.moving_deferred_todo : router.route_todo;
    queue.swap(router.pending_route_todo);
    pnr::MovingStageState<Task> moving;
    std::array<pnr::route_detail::RouteStageReport, 6> reports{};
    int low_progress = 0;
    router.performMovingRelocation(moving, low_progress, reports, [](const char *) {});
    require(router.route_todo.size() == 1 && task.to->coord == sink,
            "Moving must dispatch the requeued trunk before trying sink placements");
    require(router.routeTaskOrFail(router.route_todo.front(), "Moving destinations", 80, true, true),
            "the requeued trunk could not recover its Takeoff");
    require(task.from->coord == source && task.to->coord == sink,
            "a proven occupied Takeoff can recover both current placements");
    expectPath(mesh.route(task), original);
    expectPath(mesh.route(transit.task), transit.bypass);
    mesh.audit();
}

// Exercise both admission paths for a Takeoff lost during Moving destinations.
// Called by runRoutingEngineRegression() for 7.8_restore_takeoff_after_failed_repair.
void case78()
{
    restoreTakeoff(false);
    restoreTakeoff(true);
}

} // namespace routing_engines
