#include "Mesh.h"
#include "RouteTaskTiming.h"

namespace routing_engines
{

void case736()
{
    Mesh mesh;
    const Coord source{1, 4}, sink{8, 4}, peer{1, 6}, alternative{7, 4};
    auto task = connection(mesh, source, sink);
    auto &sibling = mesh.cell(peer, "sibling", {{"I0", false}});
    mesh.net(*task.from, "O", sibling, "I0", "request");
    auto seed = mesh.task(*task.net, *task.from, sibling);
    const auto old_seed = mesh.line({source, peer});
    const auto new_seed = mesh.line({alternative, peer}, output_local, input_local, 1);
    const auto expected = mesh.line({alternative, sink});
    mesh.packable(alternative);
    mesh.finalize();
    mesh.store(seed, old_seed);
    task.fanout = true;
    task.attempt = 1;

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_todo.push_back(task);
    pnr::MovingStageState<Task> moving;
    int low_progress = 0;
    std::array<pnr::route_detail::RouteStageReport, 6> reports{};
    router.performMovingRelocation(moving, low_progress, reports, [](const char *) {});

    require(router.routeTaskIsComplete(task), "the scheduler did not recover the blocked Fanout");
    require(task.from->coord == alternative && task.to->coord == sink &&
                sibling.coord == peer && router.moving_focus_inst == task.from,
            "the scheduler did not transfer the focus to the relocated driver");
    expectPath(mesh.route(task), expected);
    const auto displaced = [&](const auto &tasks)
    {
        return std::ranges::any_of(tasks, [&](const auto &queued)
            { return queued.fanout && queued.from == task.from && queued.to == &sibling; });
    };
    // The move invalidates the old Takeoff and returns the sibling to the Fanout queue.
    require(displaced(router.route_todo) || displaced(router.moving_deferred_todo),
            "the displaced sibling disappeared from the Moving queues");
    seed.fanout = true;
    require(router.routeNetTask(seed, 0), "the sibling could not use the relocated driver's Takeoff");
    expectPath(mesh.route(seed), new_seed);
    mesh.audit();
}
// Move the upstream driver after the scheduler exhausts its sink and placed recovery paths.
// Called by runRoutingEngineRegression() for 7.36_moving_relocates_driver_after_sink_exhaustion.

} // namespace routing_engines
