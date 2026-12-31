#include "Mesh.h"
#include "MovingLimits.h"
#include "RouteMoving.h"
#include "RouteTaskObserver.h"
#include "on_return.h"

#include <utility>

namespace routing_engines
{
// Check that a reached sink needs only a downstream move, even with placement trials left.
// Called by case8202() with the production depth and with a single placement trial.
static void checkReachedSinkOrder(size_t trial_limit)
{
    using pnr::route_detail::RouteTaskObserver;
    Mesh mesh;
    constexpr Coord start{1, 4}, end{8, 4}, driver_site{6, 4}, sink_site{3, 4};
    constexpr Coord supply{1, 1}, enable{5, 1}, load{8, 7}, new_load{3, 7};
    auto &source = mesh.cell(supply, "source", {{"O", true}}, true);
    auto &driver = mesh.cell(start, "driver", {{"I0", false}, {"O", true}}, true);
    auto &control = mesh.cell(enable, "control", {{"O", true}}, true);
    auto &sink = mesh.cell(end, "sink", {{"I0", false}, {"I1", false}, {"O", true}}, true);
    auto &child = mesh.cell(load, "child", {{"I0", false}}, true);
    source.outline.fixed = control.outline.fixed = true;
    mesh.packable(driver_site);
    mesh.packable(sink_site);
    mesh.packable(new_load);
    auto trigger = mesh.task(mesh.net(driver, "O", sink, "I0", "trigger"), driver, sink);
    auto input = mesh.task(mesh.net(source, "O", driver, "I0", "feed"), source, driver);
    auto other = mesh.task(mesh.net(control, "O", sink, "I1", "enable"), control, sink, "I1");
    auto output = mesh.task(mesh.net(sink, "O", child, "I0", "output"), sink, child);

    const auto retained = mesh.line({supply, start});
    mesh.store(input, retained);
    Route old_control{mesh.pin(enable, output_local, true), mesh.jump(enable, end, output_local, 45, 1, true)};
    mesh.ground(old_control, end, 45, secondary_local);
    mesh.store(other, old_control);
    mesh.store(output, mesh.line({end, load}));
    mesh.line({driver_site, end});
    mesh.line({{6, 1}, driver_site});
    const auto request = mesh.line({start, sink_site});
    Route second{mesh.pin(enable, output_local, true), mesh.jump(enable, sink_site, output_local, 45, 1, true)};
    mesh.ground(second, sink_site, 45, secondary_local);
    const auto downstream = mesh.line({sink_site, new_load});
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
    auto &limit = pnr::route_detail::moving_depth_limit;
    const auto saved_limit = std::exchange(limit, trial_limit);
    size_t sink_passes = 0, upstream_moves = 0;
    // Count movement of the trigger sink and requests to displace the driver's source.
    // Called by TaskCongestionDiagnostic while case8202() routes the trigger.
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (entering && operation == "moveSinkAndReconnect" && task.to == &sink)
            ++sink_passes;
        if (entering && operation == "routeWithDriverMoving" && task.to == &driver)
            ++upstream_moves;
    };
    const RouteTaskObserver::Callback callback(observe);
    const auto previous = std::exchange(RouteTaskObserver::current, &callback);
    // Restore the caller's observer and production placement limit.
    // Called when case8202() exits.
    const on_return restore([&]
    {
        RouteTaskObserver::current = previous;
        limit = saved_limit;
    });
    startMovingStageTimers(router);
    std::string reason;
    const bool routed = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(routed && router.routeTaskIsComplete(trigger), "failed to finish the trigger. " + reason);
    require(sink_passes == 2 && upstream_moves == 0,
            std::format("expected two sink passes without upstream relocation, got {} and {}", sink_passes, upstream_moves));
    require(driver.coord == start && sink.coord == sink_site && child.coord == new_load,
            "the sink and its load must move while the driver stays in place");
    expectPath(mesh.route(input), retained);
    expectPath(mesh.route(trigger), request);
    expectPath(mesh.route(other), second);
    expectPath(mesh.route(output), downstream);
    mesh.audit();
}

// Exercise both a partial and an exhausted first pass on the same mesh.
// Called by runRoutingEngineRegression() for 8.202_moving_prefers_sink_with_all_inputs.
void case8202()
{
    checkReachedSinkOrder(pnr::route_detail::moving_depth_limit);
    checkReachedSinkOrder(1);
}
} // namespace routing_engines
