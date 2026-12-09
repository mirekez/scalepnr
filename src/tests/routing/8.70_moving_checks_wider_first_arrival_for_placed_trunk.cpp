#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case870()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(28, 36);
    constexpr Coord driver{12, 31}, sink{20, 10};
    auto request = connection(mesh, driver, sink);
    const auto expected = mesh.line({driver, {6, 25}, {12, 21}, {6, 17}, {12, 13},
                                     {6, 9}, {6, 5}, {17, 5}, {20, 8}, sink});
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.route_preemption_enabled = false;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const auto forward_before = work(Engine::moving_destination);
    const auto backward_before = work(Engine::backward_join);
    const bool connected = traceMovingConnection(router, request, false);
    require(active.finish(connected), "the placed trunk missed its wider first Takeoff");
    require(work(Engine::moving_destination) == forward_before,
            "the placed trunk traced forward before checking its wider Takeoff");
    require(work(Engine::backward_join) - backward_before <= 3 * full_search_states_per_hop / 2,
            "the wider Takeoff exceeded the shared placed Grounding allowance");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_wider_arrivals") && event.contains("success=true");
    }), "the placed trunk used a different routing phase");
    require(request.from->coord == driver && request.to->coord == sink,
            "routing changed a placed endpoint");
    expectPath(mesh.route(request), expected);
    mesh.audit();
}
// Check the placed trunk's nine-JUMP Takeoff through the wider corridor within the existing allowance.
// Called by runRoutingEngineRegression() for 8.70_moving_checks_wider_first_arrival_for_placed_trunk.

} // namespace routing_engines
