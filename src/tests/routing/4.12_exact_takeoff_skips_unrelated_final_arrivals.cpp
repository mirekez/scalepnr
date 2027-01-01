#include "Mesh.h"
#include "TraceRouteForward.h"

#include <array>

namespace routing_engines
{
// Reach a distant exact arrival before spending the allowance in an unrelated corridor.
// Called by case412() for an ordinary Takeoff and a moved output with a checked component.
// Each pair of lanes creates a distinct path through the preferred corridor.
static void checkDistantTakeoff(bool moved_output)
{
    using namespace fpga;
    Mesh mesh(12, 10);
    constexpr Coord driver{1, 4}, sink{9, 4};
    const auto expected = moved_output
        ? mesh.line({driver, {1, 1}, {4, 2}, {7, 2}, {9, 2}, {9, 3}, sink})
        : mesh.line({driver, {1, 6}, {5, 6}, {9, 6}, sink});
    const int jumps = moved_output ? 6 : 4;
    mesh.jump(driver, {2, 4}, output_local, anchor_node, 0, true);
    for (int x = 2; x < jumps; ++x)
        mesh.jump({x, 4}, {x + 1, 4}, anchor_node);
    constexpr int lanes = 12;
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump({jumps, 4}, {jumps + 1, 4}, anchor_node, 80 + lane, lane);
        const auto next = mesh.jump({jumps + 1, 4}, {jumps + 2, 4}, 80, 100 + lane, lane);
        for (int inlet = 1; inlet < lanes; ++inlet)
            mesh.arc({jumps + 1, 4}, CB_NODE_DST, 80 + inlet, CB_NODE_SRC, next.jump);
        mesh.jump({jumps + 2, 4}, {jumps + 3, 4}, 100 + lane, 120 + lane, lane);
    }
    mesh.finalize();

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 12);
    for (int depth : {jumps - 1, jumps, 12})
    {
        size_t remaining = moved_output ? 40 : 32;
        Route prefix;
        const bool joined = pnr::visitTakeoff(pnr::TakeoffFree{
            .anchor = {mesh.tile(driver), NodeMask{0, 1} << output_local,
             mesh.tile(sink), anchor_node, prefix, remaining},
            .max_hops = depth,
            .incoming = &index,
            .component_checked = moved_output});
        require(joined == (depth >= jumps) && remaining > 0,
                "exact Takeoff missed the short branch at depth " + std::to_string(depth));
        if (joined)
        {
            prefix.insert(prefix.end(), expected.end() - 2, expected.end());
            expectPath(prefix, expected);
        }
        else
            require(prefix.empty(), "a depth-limited Takeoff kept an incomplete path");
        mesh.audit();
    }
}

// Check exact Takeoffs across unrelated final arrivals at three different depths.
// Called by runRoutingEngineRegression() for 4.12_exact_takeoff_skips_unrelated_final_arrivals.
// Each pair of lanes adds a physical two-JUMP path across independent fabric resources.
void case412()
{
    checkDistantTakeoff(false);
    checkDistantTakeoff(true);
    using namespace fpga;
    Mesh mesh(12, 12);
    constexpr Coord driver{5, 5}, sink{5, 6};
    const auto expected = mesh.line({driver, {8, 5}, {8, 6}, sink});
    constexpr std::array dead_anchors{Coord{5, 6}, Coord{4, 6}};
    constexpr int lanes = 13, first_arrival = 80, last_arrival = 110;
    for (const auto anchor : dead_anchors)
    {
        const auto dead_end = anchor + (anchor - driver);
        for (int lane = 0; lane < lanes; ++lane)
        {
            mesh.jump(driver, anchor, output_local, first_arrival + lane, lane, true);
            const auto exit = mesh.jump(anchor, dead_end, first_arrival, last_arrival + lane, lane);
            for (int arrival = 1; arrival < lanes; ++arrival)
                mesh.arc(anchor, CB_NODE_DST, first_arrival + arrival, CB_NODE_SRC, exit.jump);
        }
    }
    mesh.finalize();

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 12);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(driver), NodeMask{0, 1} << output_local};
    constexpr size_t takeoff_allowance = 250;
    size_t direct_work_left = takeoff_allowance;
    Route direct_prefix;
    const bool joined = pnr::visitTakeoff(pnr::TakeoffDirect{
        .anchor = {*fixed.tile, fixed.output_locals, mesh.tile(sink), anchor_node, direct_prefix, direct_work_left},
        .incoming = index});
    require(!joined && direct_prefix.empty(), "the adjacent DST cannot be reached in one JUMP");
    require(direct_work_left == takeoff_allowance - 1,
            "a one-JUMP exact Takeoff expanded " +
            std::to_string(takeoff_allowance - direct_work_left) + " states for unrelated arrivals");

    size_t work_left = takeoff_allowance;
    const auto route = pnr::visitBackwardTraceToTakeoff(
        mesh.tile(sink), NodeMask{0, 1} << input_local, driver, index, {}, {},
        nullptr, nullptr, takeoff_allowance, {}, Engine::moving_trunk, {}, {&fixed, 1}, {},
        nullptr, {}, nullptr, {}, &work_left, driver, {.held_sink = sink}, takeoff_allowance, 4);
    require(route.success && route.used_fixed_takeoff,
            "arrivals at the hop limit exhausted the exact Takeoff before its three-JUMP path");
    require(route.expansions_used == takeoff_allowance - work_left &&
                route.expansions_used < takeoff_allowance,
            "the exact Takeoff did not stay within its shared allowance");
    expectPath(route.fragments, expected);
    mesh.audit();
}
}
