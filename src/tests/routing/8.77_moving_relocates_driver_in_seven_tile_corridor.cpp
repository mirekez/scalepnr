#include "Mesh.h"

namespace routing_engines
{

void case877()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord original_driver{9, 0}, relocated_driver{7, 1}, sink{9, 9};
    constexpr Coord first_arrival{0, 4}, south_turn{0, 9}, grounding_approach{7, 9};
    auto request = connection(mesh, original_driver, sink);
    mesh.packable(relocated_driver);
    const auto expected = mesh.line(
        {relocated_driver, first_arrival, south_turn, grounding_approach, sink});
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    pnr::RouteDesign::MovingConnectionFailure enclosing_move;
    std::string reason;
    const bool connected = router.routeWithDriverMoving(
        request, nullptr, &reason, nullptr, nullptr, nullptr, &enclosing_move);
    require(connected, "the held input could not move its driver into the wider corridor: " + reason);
    require(request.from->coord == relocated_driver && request.to->coord == sink,
            "the held sink or the selected driver moved away from the proved route");
    require(router.routeTaskIsComplete(request), "the wider placement did not finish the connection");
    expectPath(mesh.route(request), expected);
    require(router.route_stats.preempt_success == 0, "the free route displaced another connection");
    mesh.audit();
}
// Reconnect a held Moving destinations input by retracing a driver placement within seven Tiles.
// Called by runRoutingEngineRegression() for 8.77_moving_relocates_driver_in_seven_tile_corridor.

} // namespace routing_engines
