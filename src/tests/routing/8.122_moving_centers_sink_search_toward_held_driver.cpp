#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
void case8122()
{
    Mesh mesh(16, 10);
    constexpr Coord origin{1, 5}, held{1, 4}, old_sink{13, 5}, nearby{12, 5}, middle{7, 5};
    auto &driver = mesh.cell(origin, "driver", {{"O", true}}, true);
    auto &receiver = mesh.cell(held, "held", {{"I0", false}});
    auto &sink = mesh.cell(old_sink, "sink", {{"I0", false}}, true);
    auto &net = mesh.net(driver, "O", receiver, "I0", "tree");
    mesh.net(driver, "O", sink, "I0", "tree");
    const auto completed = mesh.task(net, driver, receiver);
    auto trigger = mesh.task(net, driver, sink);
    trigger.fanout = true;
    mesh.packable(nearby);
    mesh.packable(middle);
    const auto existing = mesh.line({origin, held});
    mesh.line({origin, {6, 5}, nearby}, output_local, input_local, 1);
    mesh.line({origin, middle}, output_local, input_local, 2);
    mesh.finalize();
    mesh.store(completed, existing);

    auto &router = mesh.router;
    startMovingStageTimers(router);
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest enclosing(router, completed, true);
    pnr::RouteDesign::ActiveRouteRequest branch(router, trigger, true);
    std::string reason;
    require(router.routeWithDriverMoving(trigger, nullptr, &reason), reason);
    require(branch.finish(true) && enclosing.finish(true) && !router.routeStageSearchCancelled(),
            "Moving failed to finish both branches");
    require(router.routeTaskIsComplete(trigger) && router.routeTaskIsComplete(completed),
            "Moving left an output disconnected");
    require(driver.coord == origin && receiver.coord == held && sink.coord == middle,
            "Moving did not choose the reachable midpoint while the driver was held");
    expectPath(mesh.route(completed), existing);
    mesh.audit();
}
// Choose a reachable sink position toward the driver held by a completed sibling.
// Called by runRoutingEngineRegression() for 8.122_moving_centers_sink_search_toward_held_driver.
} // namespace routing_engines
