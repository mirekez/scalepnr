#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case872()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(28, 36);
    constexpr Coord driver{22, 30}, sink{11, 5};
    auto request = connection(mesh, driver, sink);
    const auto expected = mesh.line({driver, {16, 26}, {16, 21}, {16, 16}, {16, 11},
                                     {16, 8}, {5, 8}, {5, 7}, {5, 6}, sink});
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.route_preemption_enabled = false;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const auto forward_before = work(Engine::moving_destination);
    const auto short_before = work(Engine::backward_join);
    const auto wider_before = work(Engine::moving_trunk);
    const bool connected = traceMovingConnection(router, request, false);
    require(active.finish(connected), "the placed trunk missed its wider suffix after the first Takeoff");
    require(work(Engine::moving_destination) == forward_before,
            "a Forward trace started before the wider suffix was checked");
    require(work(Engine::backward_join) - short_before <= full_search_states_per_hop,
            "the short placed check exceeded its Grounding allowance");
    require(work(Engine::moving_trunk) - wider_before <= full_search_states_per_hop / 2,
            "the wider suffix exceeded its share of the Grounding allowance");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_wider_arrivals") && event.contains("success=true");
    }), "the connection skipped the wider first-arrival search");
    require(request.from->coord == driver && request.to->coord == sink,
            "routing changed a placed endpoint");
    expectPath(mesh.route(request), expected);
    mesh.audit();
}
// Check a distant placed trunk whose free path leaves the five-Tile corridor after its first arrival.
// Called by runRoutingEngineRegression() for 8.72_moving_checks_wider_suffix_after_ordinary_takeoff.

} // namespace routing_engines
