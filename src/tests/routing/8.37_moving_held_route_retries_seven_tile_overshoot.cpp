#include "Mesh.h"

namespace routing_engines
{
namespace
{

void checkHeldRouteOvershoot(int detour, bool expected)
{
    Mesh mesh;
    constexpr Coord driver{8, 1}, sink{8, 8};
    auto task = connection(mesh, driver, sink);
    task.from->outline.fixed = task.to->outline.fixed = true;
    const int outer_x = driver.x - detour;
    const auto path = detour == 8
        ? mesh.line({driver, {2, 3}, {0, 4}, {0, 6}, {2, 7}, sink})
        : mesh.line({driver, {outer_x, 3}, {outer_x, 5}, {outer_x, 7}, {outer_x, 8}, sink});
    if (detour == 5)
        mesh.line({driver, {1, 5}, sink}, output_local, input_local, 1);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    router.route_preemption_enabled = true;
    const auto driver_pos = task.from->pos;
    const auto sink_pos = task.to->pos;
    std::string reason;
    const bool complete = router.routeWithDriverMoving(
        task, nullptr, &reason, nullptr, nullptr, nullptr, nullptr, /*fixed_endpoints=*/true);
    require(complete == expected && router.routeTaskIsComplete(task) == expected,
            std::format("held route with {} Tiles of overshoot returned {}: {}",
                        detour, complete, reason));
    if (expected)
        expectPath(mesh.route(task), path);
    require(task.from->coord == driver && task.to->coord == sink &&
                task.from->pos == driver_pos && task.to->pos == sink_pos &&
                router.pending_route_todo.empty(),
            "held routing moved a fixed endpoint or deferred the connection");
    mesh.audit();
}
// Check the fixed placements, exact JUMPs and ownership for one lateral detour.
// Called by case837() at the ordinary limit, the retry limit and beyond it.

} // namespace

void case837()
{
    checkHeldRouteOvershoot(5, true);
    checkHeldRouteOvershoot(7, true);
    checkHeldRouteOvershoot(8, false);
}
// Exercise the seven-Tile fixed-endpoint retry after the ordinary corridor fails.
// Called by runRoutingEngineRegression() for 8.37_moving_held_route_retries_seven_tile_overshoot.

} // namespace routing_engines
