#include "Mesh.h"

#include <algorithm>
#include <iterator>

namespace routing_engines
{

static void checkWiderFirstArrival(std::initializer_list<Coord> path, Coord decoy_origin)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(18, 64);
    const Coord driver = *path.begin(), sink = *std::prev(path.end());
    auto request = connection(mesh, driver, sink);
    const auto expected = mesh.line(path);

    const Coord ordinary_arrival{driver.x, driver.y + (sink.y > driver.y ? 1 : -1)};
    mesh.jump(driver, ordinary_arrival, output_local, 74, 2, true);
    const auto decoy = mesh.jump(decoy_origin, sink, landing_node, 73, 1);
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
// Reconnect a held sink through an exact wider first Takeoff even when a nearer first arrival is free.
// Called by case895() for the shorter and longer physical routes from the 50k failures.

void case895()
{
    checkWiderFirstArrival({{12, 3}, {5, 7}, {5, 14}, {5, 20}, {5, 26},
                            {5, 32}, {5, 33}, {11, 33}, {12, 33}}, {12, 32});
    checkWiderFirstArrival({{11, 62}, {4, 58}, {4, 55}, {4, 49}, {4, 43}, {4, 37},
                            {4, 30}, {4, 24}, {5, 20}, {5, 14}, {5, 8}, {12, 3},
                            {11, 2}}, {11, 3});
}
// Find the eight- and twelve-JUMP routes through their wider first arrivals.
// Called by runRoutingEngineRegression() for 8.95_moving_joins_remote_wider_first_arrival.

} // namespace routing_engines
