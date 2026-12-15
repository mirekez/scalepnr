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

static void checkShortReturnFromOrdinaryArrival()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(36, 22);
    constexpr Coord driver{26, 5}, first{26, 6}, sink{8, 10}, turn{8, 16};
    constexpr Coord wider_arrival{32, 5};
    constexpr int first_visit = 72, last_visit = 73, terminal_joint = 61;
    constexpr int decoy_lanes = 7, decoy_dst = 100;

    auto request = connection(mesh, driver, sink);
    Route expected{mesh.pin(driver, output_local, true),
        mesh.jump(driver, first, output_local, landing_node, 0, true),
        mesh.jump(first, sink, landing_node, first_visit),
        mesh.jump(sink, turn, first_visit, landing_node),
        mesh.jump(turn, sink, landing_node, last_visit)};
    mesh.ground(expected, sink, last_visit, input_local, terminal_joint);
    mesh.jump(driver, wider_arrival, output_local, landing_node, 1, true);
    mesh.arc(wider_arrival, CB_NODE_DST, landing_node, CB_NODE_JOINT, terminal_joint);

    Coord downstream = turn;
    for (int x = 12; x < 23; ++x)
    {
        const Coord upstream{x, 14};
        for (int lane = 0; lane < decoy_lanes; ++lane)
        {
            const auto jump = mesh.jump(upstream, downstream, decoy_dst,
                downstream == turn ? landing_node : decoy_dst + lane, lane);
            for (int entry = 1; entry < decoy_lanes; ++entry)
                mesh.arc(upstream, CB_NODE_DST, decoy_dst + entry, CB_NODE_SRC, jump.jump);
        }
        downstream = upstream;
    }
    mesh.finalize();

    const auto before = work(Engine::moving_trunk) + work(Engine::backward_join);
    std::string reason;
    const bool routed = mesh.router.routeWithDriverMoving(request, nullptr, &reason,
        nullptr, nullptr, nullptr, nullptr, /*fixed_endpoints=*/true);
    require(routed && mesh.router.routeTaskIsComplete(request),
            "the wider first-arrival search missed the short return: " + reason);
    require(work(Engine::moving_trunk) + work(Engine::backward_join) - before < full_search_states_per_hop,
            "the short wider return used the deep search allowance");
    require(request.from->coord == driver && request.to->coord == sink, "a fixed endpoint moved");
    expectPath(mesh.route(request), expected);
    mesh.audit();
}
// Prove a four-JUMP return at fixed endpoints before exploring a dense longer corridor.
// Called by case895() alongside the routes that begin with a wider first JUMP.
// Each decoy lane requires distinct numeric JUMPs and directed Crossbar arcs.

void case895()
{
    checkShortReturnFromOrdinaryArrival();
    checkWiderFirstArrival({{12, 3}, {5, 7}, {5, 14}, {5, 20}, {5, 26},
                            {5, 32}, {5, 33}, {11, 33}, {12, 33}}, {12, 32});
    checkWiderFirstArrival({{11, 62}, {4, 58}, {4, 55}, {4, 49}, {4, 43}, {4, 37},
                            {4, 30}, {4, 24}, {5, 20}, {5, 14}, {5, 8}, {12, 3},
                            {11, 2}}, {11, 3});
}
// Find four-, eight-, and twelve-JUMP routes before spending the full placed search allowance.
// Called by runRoutingEngineRegression() for 8.95_moving_joins_remote_wider_first_arrival.

} // namespace routing_engines
