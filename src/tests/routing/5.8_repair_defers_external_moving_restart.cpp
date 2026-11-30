#include "Mesh.h"
#include "RouteTaskTiming.h"

namespace routing_engines
{

void case58()
{
    Mesh mesh;
    const Coord old{1, 4}, selected{3, 4}, former_relay{4, 4}, relay{6, 4}, sink{8, 4};
    auto &focus = mesh.cell({5, 7}, "other_focus", {{"O", true}});
    auto &driver = mesh.cell(old, "driver", {{"O", true}}, true);
    auto &receiver = mesh.cell(sink, "sink", {{"I0", false}}, true);
    auto &signal = mesh.net(driver, "O", receiver, "I0", "restart");
    auto task = mesh.task(signal, driver, receiver);
    mesh.packable(selected);
    const auto original = mesh.line({old, former_relay, sink});
    const auto replacement = mesh.line({selected, relay, sink});
    mesh.finalize();
    mesh.store(task, original);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.moving_focus_inst = &focus;
    pnr::MovingStageState<Task> moving;
    require(router.queueRepairRestart(task), "the failed Repair did not release the source tree");
    mesh.tile(old).cb_type->local_src[output_local].nodes.clearBit(original[1].jump);
    mesh.finalize();
    router.pending_route_todo.push_back(task);

    const auto deferred = router.routeRepairRestarts("Moving destinations", 80, true,
                                                     nullptr, moving.source_retry_todo, &moving);
    require(!deferred.failed && deferred.attempted == 0 &&
                router.moving_focus_inst == &focus && router.route_todo.empty() &&
                router.pending_route_todo.empty() && router.repair_restart_todo.empty() &&
                router.moving_deferred_todo.size() == 1,
            "the foreign restart must wait in the existing Moving deferred queue");
    require(mesh.route(task).empty() && driver.coord == old,
            "routing the foreign task disturbed the active focus");

    router.restoreMovingDeferredTasks(moving);
    router.moving_focus_inst = nullptr;
    std::array<pnr::route_detail::RouteStageReport, 6> reports{};
    int low_progress = 0;
    router.performMovingRelocation(moving, low_progress, reports, [](const char *) {});
    require(router.route_todo.size() == 1 && router.moving_deferred_todo.empty(),
            "the restart must return when Moving ends the previous focus");
    require(router.routeTaskOrFail(router.route_todo.front(), "Moving destinations", 80, true, true),
            "the restarted trunk must reach the placed sink from a legal new Takeoff");
    require(driver.coord == selected && receiver.coord == sink,
            "the released trunk did not move only its driver");
    expectPath(mesh.route(task), replacement);
    mesh.audit();
}
// Defer a foreign Repair restart until the current Moving focus is finished.
// Called by runRoutingEngineRegression() for 5.8_repair_defers_external_moving_restart.

} // namespace routing_engines
