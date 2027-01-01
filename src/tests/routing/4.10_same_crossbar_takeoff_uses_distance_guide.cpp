#include "Mesh.h"

namespace routing_engines
{
// Route a five-JUMP return to the driver's Crossbar within the existing state allowance.
// Called by runRoutingEngineRegression() for 4.10_same_crossbar_takeoff_uses_distance_guide.
// Each lane adds physical JUMPs between distinct Tiles, beyond one Crossbar mask.
void case410()
{
    using namespace fpga;
    Mesh mesh(12, 12);
    constexpr Coord endpoint{5, 5}, first{7, 5}, second{8, 4}, third{8, 3}, fourth{7, 4};
    constexpr Coord dead_first{4, 5}, dead_second{3, 5}, dead_third{2, 5}, dead_fourth{1, 5};
    const auto expected = mesh.line({endpoint, first, second, third, fourth, endpoint});
    constexpr int lanes = 13, first_arrival = 80, second_arrival = 100, third_arrival = 120;
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(endpoint, dead_first, output_local, first_arrival + lane, lane, true);
        const auto early_exit = mesh.jump(dead_first, dead_second, first_arrival,
                                          second_arrival + lane, lane);
        const auto middle_exit = mesh.jump(dead_second, dead_third, second_arrival,
                                           third_arrival + lane, lane);
        const auto dead_exit = mesh.jump(dead_third, dead_fourth, third_arrival,
                                         anchor_node + lane, lane);
        for (int arrival = 1; arrival < lanes; ++arrival)
        {
            mesh.arc(dead_first, CB_NODE_DST, first_arrival + arrival, CB_NODE_SRC, early_exit.jump);
            mesh.arc(dead_second, CB_NODE_DST, second_arrival + arrival, CB_NODE_SRC, middle_exit.jump);
            mesh.arc(dead_third, CB_NODE_DST, third_arrival + arrival, CB_NODE_SRC, dead_exit.jump);
        }
    }
    mesh.finalize();
    auto index = pnr::buildBackwardResolveIndex(mesh.device, endpoint, 12);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(endpoint), NodeMask{0, 1} << output_local};
    constexpr size_t takeoff_allowance = 250;
    size_t work_left = takeoff_allowance;
    const auto route = pnr::visitBackwardTraceToTakeoff(
        mesh.tile(endpoint), NodeMask{0, 1} << input_local, endpoint, index, {}, {},
        nullptr, nullptr, takeoff_allowance, {}, Engine::moving_trunk, {}, {&fixed, 1}, {},
        nullptr, {}, nullptr, {}, &work_left, endpoint, {}, takeoff_allowance, 5);
    require(route.success && route.used_fixed_takeoff,
            "the free return to the driver Crossbar exhausted the Takeoff allowance");
    require(route.expansions_used == takeoff_allowance - work_left &&
                route.expansions_used < takeoff_allowance,
            "the return did not stay within the shared Takeoff allowance");
    expectPath(route.fragments, expected);
    mesh.audit();
}
}
