#include "Mesh.h"

#include <array>

namespace routing_engines
{

// Stop the reverse distance measurement once it reaches the mapped driver LOCAL.
// Called by runRoutingEngineRegression() for 4.13_takeoff_stops_distance_guide_at_driver.
// Each lane adds distinct physical predecessors beyond the driver.
void case413()
{
    using namespace fpga;
    Mesh mesh(12, 12);
    constexpr Coord driver{5, 5}, sink{4, 6};
    const auto expected = mesh.line({driver, {7, 5}, {8, 4}, {8, 3}, {7, 4}, sink});
    constexpr std::array upstream{driver, Coord{5, 6}, Coord{6, 6}, Coord{7, 6},
                                  Coord{8, 6}, Coord{9, 6}, Coord{9, 7}};
    constexpr int first_lane = 90, lane_count = 13;
    for (int lane = 0; lane < lane_count; ++lane)
    {
        const int arrival = first_lane + lane;
        mesh.arc(driver, CB_NODE_DST, arrival, CB_NODE_SRC, expected[1].jump);
        for (size_t hop = 1; hop < upstream.size(); ++hop)
            mesh.jump(upstream[hop], upstream[hop - 1], arrival, arrival, lane);
    }
    mesh.finalize();

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 12);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(driver), NodeMask{0, 1} << output_local};
    constexpr size_t allowance = 250;
    size_t work_left = allowance;
    const auto route = pnr::visitBackwardTraceToTakeoff(
        mesh.tile(sink), NodeMask{0, 1} << input_local, driver, index, {}, {},
        nullptr, nullptr, allowance, {}, Engine::moving_trunk, {}, {&fixed, 1}, {},
        nullptr, {}, nullptr, {}, &work_left, driver, {.held_sink = sink}, allowance, 12);
    require(route.success && route.used_fixed_takeoff, "the driver could not reach the sink");
    require(route.expansions_used == allowance - work_left && route.expansions_used < 50,
            "the Takeoff spent " + std::to_string(route.expansions_used) +
            " states measuring past the mapped driver output");
    expectPath(route.fragments, expected);
    mesh.audit();
}

} // namespace routing_engines
