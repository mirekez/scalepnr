#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
static void checkHeldReturn(int driver_column, int turn_column, bool expected)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(30, 20);
    constexpr Coord sink{25, 3}, parent_driver{26, 3};
    const Coord driver{driver_column, 16};
    auto &source = mesh.cell(driver, "source", {{"O", true}});
    auto &held = mesh.cell(sink, "held", {{"I0", false}, {"I1", false}});
    auto &parent_source = mesh.cell(parent_driver, "parent", {{"O", true}});
    auto task = mesh.task(mesh.net(source, "O", held, "I0", "return"), source, held);
    auto parent = mesh.task(mesh.net(parent_source, "O", held, "I1", "parent"), parent_source, held, "I1");
    const Coord turn{turn_column, 8};
    const Coord next{driver_column == 7 ? 1 : 0, 8};
    const auto path = mesh.line({driver, {25, 12}, turn, next, {7, 4}, {24, 3}, {24, 2}, sink});
    Route existing{mesh.pin(parent_driver, output_local, true),
                   mesh.jump(parent_driver, sink, output_local, 38, 1, true)};
    mesh.ground(existing, sink, 38, secondary_local);
    mesh.finalize();
    mesh.store(parent, existing);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(&held);
    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest enclosing(router, parent, true);
    const bool connected = router.reconnectPlacedConnection(task, MovingForwardProbe::protected_endpoint);
    require(connected == expected, expected ? "missed an eligible free return to the held sink"
                                           : "allowed an excessive return beyond the driver");
    if (connected)
        expectPath(mesh.route(task), path);
    require(enclosing.finish(true) && source.coord == driver && held.coord == sink &&
            router.route_stats.preempt_success == 0 && !router.routeStageSearchCancelled(),
            "the return changed a held placement, displaced a route or timed out");
    expectPath(mesh.route(parent), existing);
    mesh.audit();
}
// Check the long return with both endpoints fixed and an existing route at the sink.
// Called by case7113() with the return ending on or beyond the driver column.

void case7113()
{
    checkHeldReturn(7, 7, true);
    checkHeldReturn(7, 6, true);
    checkHeldReturn(2, 2, true);
    checkHeldReturn(2, 1, false);
}
// Distinguish an interior return from a JUMP that also goes beyond an endpoint.
// Called by runRoutingEngineRegression() for 7.113_moving_returns_between_held_endpoints.
} // namespace routing_engines
