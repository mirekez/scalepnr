#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
static void checkHeldInputPlacement(bool nearby)
{
    Mesh mesh(16, 10);
    constexpr Coord source{4, 5}, origin{14, 5}, target{6, 5}, close{5, 5}, far{12, 5};
    auto &held = mesh.cell(source, "held", {{"I0", false}, {"O", true}}, true);
    auto &driver = mesh.cell(origin, "driver", {{"I0", false}, {"O", true}}, true);
    auto &sink = mesh.cell(target, "sink", {{"I0", false}, {"O", true}}, true);
    auto &outer = mesh.net(sink, "O", held, "I0", "outer");
    auto &input = mesh.net(held, "O", driver, "I0", "input");
    auto &output = mesh.net(driver, "O", sink, "I0", "output");
    auto enclosing = mesh.task(outer, sink, held);
    auto upstream = mesh.task(input, held, driver);
    auto trigger = mesh.task(output, driver, sink);
    const auto existing = mesh.line({target, source});
    mesh.packable(far);
    mesh.line({far, target});
    mesh.line({source, {8, 6}, far});
    if (nearby)
    {
        mesh.packable(close);
        mesh.line({close, {5, 6}, target});
        mesh.line({source, close});
    }
    mesh.finalize();
    mesh.store(enclosing, existing);

    auto &router = mesh.router;
    startMovingStageTimers(router);
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(&held);
    pnr::RouteDesign::ActiveRouteRequest parent(router, enclosing, true);
    std::string reason;
    require(router.routeWithDriverMoving(trigger, nullptr, &reason), reason);
    require(parent.finish(true) && !router.routeStageSearchCancelled(), "unfinished enclosing move");
    require(driver.coord == (nearby ? close : far), "wrong driver site in feedback loop");
    require(sink.coord == target && held.coord == source, "moved a held endpoint");
    require(router.routeTaskIsComplete(enclosing) && router.routeTaskIsComplete(upstream) &&
            router.routeTaskIsComplete(trigger), "incomplete feedback loop");
    expectPath(mesh.route(enclosing), existing);
    router.moving_input_cells.erase(&held);
    mesh.audit();
}
// Check placement preference and fallback while an enclosing route holds both endpoints.
// Called by case8123().

void case8123()
{
    checkHeldInputPlacement(true);
    checkHeldInputPlacement(false);
}
// Exercise a feedback loop with and without a nearby legal driver position.
// Called by runRoutingEngineRegression() for 8.123_moving_prefers_driver_near_held_input.
} // namespace routing_engines
