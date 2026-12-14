#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case893()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(18, 36);
    constexpr Coord driver{12, 3}, sink{12, 33};
    auto request = connection(mesh, driver, sink);
    const auto expected = mesh.line({driver, {5, 7}, {5, 14}, {5, 20}, {5, 26},
                                     {5, 32}, {5, 33}, {11, 33}, sink});

    const auto decoy = mesh.jump({12, 32}, sink, landing_node, 73, 1);
    mesh.arc(sink, CB_NODE_DST, decoy.dst, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    router.route_preemption_enabled = false;
    const auto before = work(Engine::moving_trunk) + work(Engine::backward_join);
    std::string reason;
    const bool routed = router.routeWithDriverMoving(request, nullptr, &reason, nullptr,
        nullptr, nullptr, nullptr, /*fixed_endpoints=*/true);
    require(routed && router.routeTaskIsComplete(request), reason);
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_remote_wider_first_arrivals") && event.contains("success=true");
    }), "the fixed driver missed the direct join from its wider first arrival");
    require(work(Engine::moving_trunk) + work(Engine::backward_join) - before <=
                2 * initial_moving_placement_states,
            "the fixed driver spent more than the wider placed search allowance");
    require(request.from->coord == driver && request.to->coord == sink,
            "the wider fixed-driver proof changed an endpoint placement");
    expectPath(mesh.route(request), expected);
    mesh.audit();
}
// Find the eight-JUMP route from the captured 50k geometry through its exact wider first arrival.
// Called by runRoutingEngineRegression() for 8.93_moving_joins_remote_wider_first_arrival.

} // namespace routing_engines
