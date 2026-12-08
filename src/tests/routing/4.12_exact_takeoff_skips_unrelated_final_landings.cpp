#include "Mesh.h"

#include <array>

namespace routing_engines
{
void case412()
{
    using namespace fpga;
    Mesh mesh(12, 12);
    constexpr Coord driver{5, 5}, sink{5, 6};
    const auto expected = mesh.line({driver, {8, 5}, {8, 6}, sink});
    constexpr std::array dead_landings{Coord{5, 6}, Coord{4, 6}};
    constexpr int lanes = 13, first_arrival = 80, last_arrival = 110;
    for (const auto landing : dead_landings)
    {
        const auto dead_end = landing + (landing - driver);
        for (int lane = 0; lane < lanes; ++lane)
        {
            mesh.jump(driver, landing, output_local, first_arrival + lane, lane, true);
            const auto exit = mesh.jump(landing, dead_end, first_arrival, last_arrival + lane, lane);
            for (int arrival = 1; arrival < lanes; ++arrival)
                mesh.arc(landing, CB_NODE_DST, first_arrival + arrival, CB_NODE_SRC, exit.jump);
        }
    }
    mesh.finalize();

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 12);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(driver), NodeMask{0, 1} << output_local};
    constexpr size_t takeoff_allowance = 250;
    size_t direct_work_left = takeoff_allowance;
    Route direct_prefix;
    const bool joined = pnr::fastSearchToDirectTakeoffAnchor(
        *fixed.tile, fixed.output_locals, mesh.tile(sink), landing_node, direct_prefix,
        direct_work_left, nullptr, {}, index, {});
    require(!joined && direct_prefix.empty(), "the adjacent DST cannot be reached in one JUMP");
    require(direct_work_left == takeoff_allowance - 1,
            "a one-JUMP exact Takeoff expanded " +
            std::to_string(takeoff_allowance - direct_work_left) + " states for unrelated landings");

    size_t work_left = takeoff_allowance;
    const auto route = pnr::traceBackwardToTakeoff(
        mesh.tile(sink), NodeMask{0, 1} << input_local, driver, index, {}, {},
        nullptr, nullptr, takeoff_allowance, {}, Engine::moving_trunk, {}, {&fixed, 1}, {},
        nullptr, {}, nullptr, {}, &work_left, driver, {.held_sink = sink}, takeoff_allowance, 4);
    require(route.success && route.used_fixed_takeoff,
            "landings at the hop limit exhausted the exact Takeoff before its three-JUMP path");
    require(route.expansions_used == takeoff_allowance - work_left &&
                route.expansions_used < takeoff_allowance,
            "the exact Takeoff did not stay within its shared allowance");
    expectPath(route.fragments, expected);
    mesh.audit();
}
// Prove the three-JUMP exact Takeoff after discarding unrelated second landings.
// Called by runRoutingEngineRegression() for 4.12_exact_takeoff_skips_unrelated_final_landings.
// Each pair of lanes adds a physical two-JUMP path across independent fabric resources.
}
