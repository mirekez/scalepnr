#include "Mesh.h"

namespace routing_engines
{
// Join an adjacent exact DST through a five-JUMP detour under ordinary and wider held-sink bounds.
// Called by case411() for a final DST and for a DST with a remaining held suffix.
// Each lane adds physical JUMPs between distinct Tiles, beyond one Crossbar mask.
static void checkAdjacentTakeoff(pnr::RouteOvershoot overshoot)
{
    using namespace fpga;
    Mesh mesh(12, 12);
    constexpr Coord endpoint{5, 5}, sink{4, 6};
    constexpr Coord first{7, 5}, second{8, 4}, third{8, 3}, fourth{7, 4};
    constexpr Coord dead_first{4, 5}, dead_second{3, 5}, dead_third{2, 5}, dead_fourth{1, 5};
    const auto expected = mesh.line({endpoint, first, second, third, fourth, sink});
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
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 12);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(endpoint), NodeMask{0, 1} << output_local};
    constexpr size_t takeoff_allowance = 250;
    size_t work_left = takeoff_allowance;
    const auto route = pnr::visitBackwardTraceToTakeoff(
        mesh.tile(sink), NodeMask{0, 1} << input_local, endpoint, index, {}, {},
        nullptr, nullptr, takeoff_allowance, {}, Engine::moving_trunk, {}, {&fixed, 1}, {},
        nullptr, {}, nullptr, {}, &work_left, endpoint, overshoot, takeoff_allowance, 5);
    require(route.success && route.used_fixed_takeoff,
            "the adjacent Takeoff exhausted its allowance on the disconnected exits");
    require(route.expansions_used == takeoff_allowance - work_left &&
                route.expansions_used < takeoff_allowance,
            "the adjacent Takeoff exceeded its shared work allowance");
    expectPath(route.fragments, expected);

    constexpr Coord held_sink{4, 7};
    work_left = takeoff_allowance;
    Route wider_prefix;
    require(pnr::visitTakeoff(pnr::TakeoffNearby{
        .anchor = {*fixed.tile, fixed.output_locals, mesh.tile(sink), anchor_node, wider_prefix, work_left},
        .incoming = &index,
        .overshoot = {.tiles = pnr::held_route_overshoot_tiles, .held_sink = held_sink},
        .max_hops = 5}),
            "the wider Takeoff exhausted its allowance when the held sink was beyond the exact DST");
    require(work_left > 0 && work_left < takeoff_allowance,
            "the wider Takeoff exceeded its shared work allowance");
    require(!wider_prefix.empty() && wider_prefix.back().to == sink &&
                routeAnchorDst(wider_prefix.back()) == anchor_node,
            "the wider Takeoff reached a different arrival");
    wider_prefix.insert(wider_prefix.end(), expected.end() - 2, expected.end());
    expectPath(wider_prefix, expected);
    mesh.audit();
}

// Check the adjacent Takeoff guide when reverse tracing ends at the sink or at a suffix DST.
// Called by runRoutingEngineRegression() for 4.11_adjacent_takeoff_uses_distance_guide.
void case411()
{
    checkAdjacentTakeoff({.held_sink = Coord{4, 6}});
    checkAdjacentTakeoff({.tiles = pnr::held_route_overshoot_tiles, .held_sink = Coord{4, 8}});
}
}
