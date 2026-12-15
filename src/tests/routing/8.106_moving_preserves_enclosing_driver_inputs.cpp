#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
void case8106()
{
    Mesh mesh(10, 10);
    constexpr Coord driver_at{3, 5}, sink_at{5, 5}, upstream_at{2, 5};
    auto &driver = mesh.cell(driver_at, "active_driver", {{"O", true}, {"I0", false}}, true);
    auto &sink = mesh.cell(sink_at, "feedback_sink", {{"I0", false}}, true);
    auto &upstream = mesh.cell(upstream_at, "upstream", {{"O", true}}, true);
    auto &request = mesh.net(driver, "O", sink, "I0", "feedback");
    auto &pending = mesh.net(upstream, "O", driver, "I0", "enclosing_input");
    auto task = mesh.task(request, driver, sink);
    auto input = mesh.task(pending, upstream, driver);
    const auto feedback_route = mesh.line({driver_at, sink_at});
    const auto incumbent = occupyJump(mesh, feedback_route[1]);
    const auto input_route = mesh.line({upstream_at, driver_at}, output_local, input_local, 1);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    startMovingStageTimers(router);
    router.moving_input_cells.insert(&driver);
    std::string reason;
    require(router.routeWithDriverMoving(task, nullptr, &reason), reason);
    expectPath(mesh.route(task), feedback_route);
    require(router.moving_input_cells.contains(&driver), "the enclosing move lost its driver");
    require(!router.routeTaskIsComplete(input), "the nested search took over the enclosing driver's input");
    router.moving_input_cells.erase(&driver);
    require(router.routeWithDriverMoving(input, nullptr, &reason), reason);
    expectPath(mesh.route(input), input_route);
    expectPath(mesh.route(task), feedback_route);
    expectPath(mesh.route(incumbent.task), incumbent.bypass);
    mesh.audit();
}
// Route a feedback connection without claiming the enclosing move's pending input.
// Called by runRoutingEngineRegression() for 8.106_moving_preserves_enclosing_driver_inputs.
} // namespace routing_engines
