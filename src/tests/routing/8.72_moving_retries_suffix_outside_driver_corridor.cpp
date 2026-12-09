#include "Mesh.h"

#include <format>

namespace routing_engines
{

void case872()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(36, 20);
    constexpr Coord driver{22, 7}, arrival{27, 11}, sink{7, 13};
    constexpr Coord outside{29, 11}, inside{24, 11}, merge{15, 12};
    auto request = connection(mesh, driver, sink);
    const auto expected = mesh.line({driver, arrival, inside, merge, sink});
    constexpr int outside_input = 40, outside_merge = 41;
    mesh.jump(arrival, outside, landing_node, outside_input);
    mesh.jump(outside, merge, outside_input, outside_merge);
    mesh.arc(merge, CB_NODE_DST, outside_merge, CB_NODE_SRC, expected[4].jump);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_preemption_enabled = false;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    const auto before = work(Engine::moving_trunk) + work(Engine::forward_join);
    const bool connected = router.routeWithDriverMoving(request, nullptr, &reason, nullptr, nullptr,
                                                       nullptr, &failure);
    const auto expanded = work(Engine::moving_trunk) + work(Engine::forward_join) - before;
    require(active.finish(connected), reason);
    require(expanded <= 12, std::format("the placed proof expanded {} states", expanded));
    require(router.routeTaskIsComplete(request) && request.from->coord == driver && request.to->coord == sink,
            "routing changed a held endpoint");
    expectPath(mesh.route(request), expected);
    mesh.audit();
}
// Check that a held input continues tracing a first arrival after a suffix leaves the driver's corridor.
// Called by runRoutingEngineRegression() for 8.72_moving_retries_suffix_outside_driver_corridor.

} // namespace routing_engines
