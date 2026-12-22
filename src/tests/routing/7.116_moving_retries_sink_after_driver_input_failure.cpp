#include "Mesh.h"
#include "MovingLimits.h"
#include "RouteMoving.h"
#include "on_return.h"

namespace routing_engines
{
static void checkSinkAfterDriverFailure()
{
    using namespace fpga;
    Mesh mesh(20, 10);
    constexpr Coord supply{16, 2}, original{16, 6}, candidate{5, 4}, load{3, 4};
    constexpr Coord new_load{13, 6}, child_at{8, 2}, new_child{13, 2};
    auto &upstream = mesh.cell(supply, "fixed_input", {{"O", true}}, true);
    upstream.outline.fixed = true;
    auto &driver = mesh.cell(original, "driver", {{"I0", false}, {"O", true}}, true);
    auto &sink = mesh.cell(load, "sink", {{"I0", false}, {"I1", false}}, true);
    auto &child = mesh.cell(child_at, "other_source", {{"O", true}}, true);
    mesh.packable(candidate);
    mesh.packable(new_load);
    mesh.packable(new_child);
    auto &root_net = mesh.net(driver, "O", sink, "I0", "trigger");
    auto &input_net = mesh.net(upstream, "O", driver, "I0", "fixed_input");
    auto &other_net = mesh.net(child, "O", sink, "I1", "other_input");
    auto trigger = mesh.task(root_net, driver, sink);
    auto input = mesh.task(input_net, upstream, driver);
    auto other = mesh.task(other_net, child, sink, "I1");
    const auto retained = mesh.line({supply, original});
    mesh.store(input, retained);
    mesh.line({candidate, load});
    mesh.line({{5, 2}, candidate});
    const auto expected = mesh.line({original, new_load});
    Route secondary{mesh.pin(new_child, output_local, true),
                    mesh.jump(new_child, new_load, output_local, 45, 1, true)};
    mesh.ground(secondary, new_load, 45, secondary_local);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
    startMovingStageTimers(router);
    std::string reason;
    const bool complete = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(complete, "driver input failure prevented the child-enabled sink move: " + reason);
    require(driver.coord == original && sink.coord == new_load && child.coord == new_child,
            "keep the original driver and move the sink with its other input source");
    require(router.routeTaskIsComplete(input) && router.routeTaskIsComplete(trigger) &&
            router.routeTaskIsComplete(other), "all three routes must finish inside Moving");
    expectPath(mesh.route(input), retained);
    expectPath(mesh.route(trigger), expected);
    expectPath(mesh.route(other), secondary);
    mesh.audit();
}
// Check that a failed driver reconnection still permits a sink trace with child moves.
// Called by case7116() with the production limit and one placement per search.

void case7116()
{
    checkSinkAfterDriverFailure();
    auto &limit = pnr::route_detail::moving_depth_limit;
    const auto original = limit;
    const on_return restore_limit([&] { limit = original; });
    limit = 1;
    checkSinkAfterDriverFailure();
}
// Verify that the driver's last placement cannot prevent an independent sink search.
// Called by runRoutingEngineRegression() for 7.116_moving_retries_sink_after_driver_input_failure.
} // namespace routing_engines
