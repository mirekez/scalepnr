#include "Mesh.h"

#include <algorithm>
#include <array>

namespace routing_engines
{

void case882()
{
    using namespace pnr::route_detail;
    Mesh mesh(18, 44);
    constexpr Coord driver{10, 3}, sink{10, 40};
    constexpr std::array detour{Coord{4, 5}, Coord{4, 9}, Coord{4, 13}, Coord{4, 17}, Coord{4, 21},
                                Coord{10, 24}, Coord{10, 28}, Coord{10, 32}, Coord{10, 36}, sink};
    auto request = connection(mesh, driver, sink);
    Route expected{mesh.pin(driver, output_local, true),
        mesh.jump(driver, detour.front(), output_local, landing_node, 0, true)};
    for (size_t hop = 1; hop < detour.size(); ++hop)
        expected.push_back(mesh.jump(detour[hop - 1], detour[hop], landing_node));
    mesh.ground(expected, sink, landing_node);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const bool complete = traceMovingConnection(router, request);
    require(complete && active.finish(complete), "the placed trunk missed the free wider corridor");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_remote_wider_arrivals") && event.contains("success=true");
    }), "the remote trunk skipped the bounded first-arrival proof");
    require(request.from->coord == driver && request.to->coord == sink &&
            router.route_stats.preempt_success == 0,
            "the placed trunk moved an endpoint or displaced another route");
    expectPath(mesh.route(request), expected);
    mesh.audit();
}
// Complete a remote placed trunk through a free route beyond the shallow JUMP and overshoot limits.
// Called by runRoutingEngineRegression() for 8.82_moving_checks_wider_remote_trunk_after_forward_trace.
// Build each physical hop because its Crossbar and numeric arrival are distinct.

} // namespace routing_engines
