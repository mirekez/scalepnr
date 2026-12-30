#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{

static void checkHeldPlacementCorridor(fpga::Coord relocated, std::optional<fpga::Coord> relay,
                                       int overshoot_tiles, bool bounded, bool should_connect)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord original{8, 6}, sink{8, 4};
    auto request = connection(mesh, relocated, sink);
    const auto expected = relay ? mesh.line({relocated, *relay, sink}) : mesh.line({relocated, sink});
    mesh.finalize();

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    size_t work_left = full_search_states_per_hop;
    size_t probes = 0;
    const pnr::RouteOvershoot overshoot{
        .tiles = overshoot_tiles,
        .held_sink = bounded ? std::optional{sink} : std::nullopt};
    const auto route = runIsolatedMovingTrace(mesh.router, request.net_name, [&]
    {
        const pnr::BackwardTakeoffCancel stop = [&] { return mesh.router.routeStageSearchCancelled(); };
        return pnr::traceBackwardToTakeoff(
            mesh.tile(sink), NodeMask{0, 1} << input_local, original, index,
            [&](Tile &, int, pnr::BackwardTakeoffChoice &choice)
            {
                ++probes;
                choice.local = output_local;
                return true;
            }, stop, nullptr, nullptr, work_left,
            [&](Tile &tile) { return tile.coord == relocated; },
            Engine::moving_trunk, {}, {}, {}, nullptr, {}, nullptr, {}, &work_left, {}, overshoot);
    });
    require(route.success == should_connect, "the held relocation used the wrong search corridor");
    require(probes == (should_connect ? 1u : 0u), "the relocation probe ran outside its corridor");
    if (should_connect)
    {
        expectPath(route.fragments, expected);
        mesh.store(request, route.fragments);
        mesh.audit();
    }
}
// Check the held driver's site bound and the additional relay space in the wider pass.
// Called by case878() for narrow, wide, and unrestricted relocation.

static void checkHeldTrunkPlacement(fpga::Coord original, bool nearby_available, fpga::Coord expected_site)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord sink{1, 3}, remote{7, 8}, nearby{1, 2};
    auto request = connection(mesh, original, sink);
    mesh.packable(remote);
    auto expected = mesh.line({remote, sink});
    if (nearby_available)
    {
        mesh.packable(nearby);
        const auto alternative = mesh.line({nearby, sink});
        if (expected_site == nearby)
            expected = alternative;
    }
    mesh.finalize();
    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    pnr::RouteDesign::MovingConnectionFailure enclosing_move;
    std::string reason;
    require(router.routeWithDriverMoving(request, nullptr, &reason, nullptr, nullptr, nullptr, &enclosing_move),
            "the held Trunk input has a free Takeoff");
    require(request.from->coord == expected_site && request.to->coord == sink,
            "unexpected driver placement for a held Trunk from " + std::to_string(original.y));
    expectPath(mesh.route(request), expected);
    mesh.audit();
}
// Check the nearby site preference, the remote fallback and ordinary angle order for a distant driver.
// Called by case878() for short and long Trunk inputs.

void case878()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord origin{5, 9}, relocated{1, 0}, entry{4, 2}, sink{5, 2};
    auto request = connection(mesh, relocated, sink);
    const auto expected = mesh.line({relocated, {2, 0}, {2, 1}, {3, 1}, entry, sink});

    constexpr int first_decoy = 100;
    constexpr int lane_count = 5;
    for (int y = entry.y; y < origin.y; ++y)
    {
        const Coord from{entry.x, y + 1}, to{entry.x, y};
        for (int lane = 0; lane < lane_count; ++lane)
        {
            const auto decoy = mesh.jump(from, to, first_decoy, first_decoy + lane, lane);
            for (int predecessor = 1; predecessor < lane_count; ++predecessor)
                mesh.arc(from, CB_NODE_DST, first_decoy + predecessor, CB_NODE_SRC, decoy.jump);
            if (to == entry)
                mesh.arc(entry, CB_NODE_DST, decoy.dst, CB_NODE_SRC, expected[expected.size() - 3].jump);
        }

    }

    mesh.finalize();
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    constexpr size_t allowance = full_search_states_per_hop;
    size_t remaining = allowance;
    const auto route = runIsolatedMovingTrace(mesh.router, request.net_name, [&]
    {
        const pnr::BackwardTakeoffCancel stop = [&] { return mesh.router.routeStageSearchCancelled(); };
        return pnr::traceBackwardToTakeoff(
            mesh.tile(sink), NodeMask{0, 1} << input_local, origin, index,
            [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
            {
                choice.local = output_local;
                return tile.coord == relocated && src == expected[1].jump;
            }, stop, nullptr, nullptr, allowance,
            [&](Tile &tile) { return tile.coord == relocated; },
            Engine::moving_trunk, {}, {}, {}, nullptr, {}, nullptr, {}, &remaining, {}, {},
            full_search_states_per_hop, std::numeric_limits<size_t>::max(), true);
    });
    require(route.success, "the angle-favored detour spent the allowance before the short driver placement");
    require(allowance - remaining == route.expansions_used && remaining != 0,
            "the relocation passes did not share the state allowance");
    expectPath(route.fragments, expected);
    mesh.store(request, route.fragments);
    mesh.audit();

    checkHeldTrunkPlacement({1, 5}, true, {1, 2});
    checkHeldTrunkPlacement({1, 5}, false, {7, 8});
    checkHeldTrunkPlacement({1, 9}, true, {7, 8});
    checkHeldPlacementCorridor({1, 4}, std::nullopt, pnr::held_route_overshoot_tiles, true, true);
    checkHeldPlacementCorridor({0, 4}, std::nullopt, pnr::held_route_overshoot_tiles, false, true);
    checkHeldPlacementCorridor({0, 4}, std::nullopt, pnr::held_route_overshoot_tiles, true, false);
    checkHeldPlacementCorridor({1, 4}, Coord{0, 4}, pnr::route_overshoot_tiles, true, false);
    checkHeldPlacementCorridor({1, 4}, Coord{0, 4}, pnr::held_route_overshoot_tiles, true, true);
}
// Check shallow driver placements and the placement preferences for short and long held inputs.
// Called by runRoutingEngineRegression() for 8.78_moving_checks_shallow_driver_placements_at_each_depth.
// Each decoy arrival leads to multiple distinct physical SRCs and needs directed Crossbar arcs.

} // namespace routing_engines
