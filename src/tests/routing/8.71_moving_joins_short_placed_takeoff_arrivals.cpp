#include "Mesh.h"

#include <array>
#include <format>

namespace routing_engines
{

void case871()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(32, 22);
    constexpr Coord driver{22, 7}, sink{7, 13};
    constexpr Coord first_arrival{27, 11}, relay{25, 12};
    auto request = connection(mesh, driver, sink);
    const auto expected = mesh.line({driver, first_arrival, relay, sink});

    constexpr int first_decoy_dst = 80, lanes = 14;
    constexpr std::array dead_end{
        Coord{10, 12}, Coord{11, 11}, Coord{12, 11}, Coord{13, 12},
        Coord{14, 12}, Coord{15, 11}, Coord{16, 11}, Coord{17, 10},
    };
    for (int lane = 0; lane < lanes; ++lane)
    {
        for (size_t tile = 0; tile + 1 < dead_end.size(); ++tile)
        {
            const auto jump = mesh.jump(dead_end[tile + 1], dead_end[tile], first_decoy_dst,
                                        first_decoy_dst + lane, lane);
            for (int predecessor = 1; predecessor < lanes; ++predecessor)
                mesh.arc(dead_end[tile + 1], CB_NODE_DST, first_decoy_dst + predecessor,
                         CB_NODE_SRC, jump.jump);
        }
        const auto ingress = mesh.jump(dead_end.front(), sink, first_decoy_dst + lane, 120 + lane, lane);
        mesh.arc(sink, CB_NODE_DST, ingress.dst, CB_NODE_LOCAL, input_local);
    }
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
    require(expanded > 0 && expanded <= full_search_states_per_hop,
            std::format("the placed Takeoff used {} states", expanded));
    require(router.routeTaskIsComplete(request) && request.from->coord == driver && request.to->coord == sink,
            "the short search did not complete at both existing placements");
    expectPath(mesh.route(request), expected);
    require(router.pending_route_todo.empty(), "the placed proof left unfinished connections");
    mesh.audit();
}
// Check that a held input finds the short route to its existing driver within one bounded pass.
// Called by runRoutingEngineRegression() for 8.71_moving_joins_short_placed_takeoff_arrivals.

} // namespace routing_engines
