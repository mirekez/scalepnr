#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case797()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(24, 18);
    constexpr Coord source{12, 7}, sink{12, 8}, turn{6, 7};
    constexpr int turn_dst = 70, sink_dst = 71, terminal_joint = 63;
    auto request = connection(mesh, source, sink);
    const auto parent = connection(mesh, {18, 10}, {20, 10});
    Route expected{mesh.pin(source, output_local, true),
        mesh.jump(source, turn, output_local, turn_dst, 0, true),
        mesh.jump(turn, sink, turn_dst, sink_dst)};
    mesh.ground(expected, sink, sink_dst, input_local, terminal_joint);
    mesh.packable(turn);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest enclosing(router, parent, false);
    std::string reason;
    const bool connected = router.moveSinkAndReconnect(request, nullptr, nullptr, &reason);
    require(connected && enclosing.finish(connected), "the destination move missed the free wider route: " + reason);
    require(request.from->coord == source && request.to->coord == sink,
            "the destination moved despite a free wider Takeoff at the existing placement");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_nearby_wider_arrivals") && event.contains("success=true");
    }), "Moving Destinations skipped the bounded wider placed-driver probe");
    require(router.route_stats.preempt_success == 0, "the free wider route displaced an owner");
    expectPath(mesh.route(request), expected);
    mesh.audit();
}
// Keep adjacent endpoints at their existing positions when a free two-JUMP route needs six Tiles of overshoot.
// Called by runRoutingEngineRegression() for 7.97_moving_checks_wider_placed_takeoff_before_destination_move.

} // namespace routing_engines
