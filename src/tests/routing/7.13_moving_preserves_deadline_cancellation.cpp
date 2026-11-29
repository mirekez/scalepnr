#include "Mesh.h"
#include "RouteTaskTiming.h"

namespace routing_engines
{

// Return an expired Moving destination attempt to the stage scheduler for its timeout report.
// Called by runRoutingEngineRegression() for 7.13_moving_preserves_deadline_cancellation.
void case713()
{
    Mesh mesh;
    const Coord source{0, 3}, old{9, 3}, selected{4, 3};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(old, "sink", {{"I0", false}}, true);
    driver.outline.fixed = true;
    mesh.packable(selected);
    auto &net = mesh.net(driver, "O", sink, "I0", "data");
    const auto task = mesh.task(net, driver, sink);
    mesh.line({source, {2, 3}, selected});
    mesh.finalize();

    auto &router = mesh.router;
    router.preserve_routes = router.moving_stage = true;
    router.moving_focus_inst = &sink;
    router.route_todo.push_back(task);
    router.route_stage_deadline_enabled = true;
    router.route_stage_deadline = std::chrono::steady_clock::now() - std::chrono::seconds(1);
    pnr::MovingStageState<Task> moving;
    std::array<pnr::route_detail::RouteStageReport, 6> reports{};
    int low_progress = 0;
    bool ordinary_failure_reported = false;
    const bool complete = router.performMovingRelocation(moving, low_progress, reports,
        [&](const char *) { ordinary_failure_reported = true; });

    require(!complete && router.route_stage_deadline_expired && !router.route_stage_failed &&
                !ordinary_failure_reported,
            "Moving did not hand its expired search back for the stage timeout report");
    require(sink.coord == old && !router.routeTaskIsComplete(task),
            "deadline cancellation moved the sink or completed the outstanding task");
    mesh.audit();
}

} // namespace routing_engines
