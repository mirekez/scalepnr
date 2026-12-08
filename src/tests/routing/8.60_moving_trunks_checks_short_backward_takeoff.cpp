#include "Mesh.h"

#include <algorithm>
#include <array>

namespace routing_engines
{
void case860()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(28, 16);
    constexpr Coord driver{1, 9}, sink{22, 4};
    auto task = connection(mesh, driver, sink);
    const auto expected = mesh.line({driver, {6, 8}, {11, 7}, {16, 6}, sink});
    constexpr int decoy_arrival = 84;
    constexpr Coord first_decoy{20, 5}, second_decoy{19, 5}, last_decoy{18, 5};
    constexpr int lanes = 14;
    const auto decoy_grounding = mesh.jump(first_decoy, sink, decoy_arrival, 18);
    mesh.arc(sink, CB_NODE_DST, 18, CB_NODE_LOCAL, input_local);
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.arc(first_decoy, CB_NODE_DST, decoy_arrival + lane, CB_NODE_SRC, decoy_grounding.jump);
        const auto into_approach = mesh.jump(second_decoy, first_decoy, decoy_arrival,
                                            decoy_arrival + lane, lane);
        const auto into_relay = mesh.jump(last_decoy, second_decoy, decoy_arrival,
                                         decoy_arrival + lane, lane);
        for (int predecessor = 1; predecessor < lanes; ++predecessor)
        {
            mesh.arc(second_decoy, CB_NODE_DST, decoy_arrival + predecessor,
                     CB_NODE_SRC, into_approach.jump);
            mesh.arc(last_decoy, CB_NODE_DST, decoy_arrival + predecessor, CB_NODE_SRC, into_relay.jump);
        }
    }
    constexpr std::array decoy_corridor{
        Coord{5, 8}, Coord{7, 8}, Coord{9, 8}, Coord{11, 8}, Coord{13, 8},
        Coord{15, 8}, Coord{17, 8},
    };
    constexpr int dead_takeoff_arrival = 112;
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(driver, decoy_corridor.front(), output_local,
                  dead_takeoff_arrival + lane, lane, true);
        for (size_t tile = 1; tile < decoy_corridor.size(); ++tile)
        {
            const auto jump = mesh.jump(decoy_corridor[tile - 1], decoy_corridor[tile],
                                        dead_takeoff_arrival, dead_takeoff_arrival + lane, lane);
            for (int predecessor = 1; predecessor < lanes; ++predecessor)
                mesh.arc(decoy_corridor[tile - 1], CB_NODE_DST, dead_takeoff_arrival + predecessor,
                         CB_NODE_SRC, jump.jump);
        }
    }
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest active(router, task, false);
    const auto forward_work = work(Engine::moving_destination);
    const auto backward_work = work(Engine::backward_join);
    const bool connected = traceMovingConnection(router, task, false);
    require(connected, "the four-JUMP placed Trunk did not complete");
    require(work(Engine::moving_destination) - forward_work < fixed_trace_budget / 4,
            "the placed Trunk traced deeply forward before checking the short Takeoff");
    require(work(Engine::backward_join) - backward_work <= full_search_states_per_hop,
            "the short backward Takeoff exceeded its Grounding allowance");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_backward") && event.contains("success=true");
    }), "the placed Trunk missed the short backward Takeoff");
    require(active.finish(connected), "the placed request remained active after routing");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Route a distant four-JUMP Trunk before the Forward trace enters disconnected exits.
// Called by runRoutingEngineRegression() for 8.60_moving_trunks_checks_short_backward_takeoff.
}
