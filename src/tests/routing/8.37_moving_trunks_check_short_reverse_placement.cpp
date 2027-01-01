#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
namespace
{

// Trace from the held sink with the supplied driver hint and audit the route at the only legal placement.
// Called by the short relay and deep placement checks in case837().
size_t traceDriverPlacement(Mesh &mesh, const Task &task, const Route &expected,
                            fpga::Coord source_hint, size_t allowance = 32768)
{
    using namespace fpga;
    const Coord driver = expected.front().from;
    const Coord sink = expected.back().to;
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 16);
    size_t work_left = allowance;
    auto routed = runIsolatedMovingTrace(mesh.router, task.net_name, [&]
    {
        const pnr::BackwardTakeoffCancel stop = [&] { return mesh.router.routeStageSearchCancelled(); };
        return pnr::visitBackwardTraceToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
            source_hint, index, [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
            {
                choice.local = output_local;
                return tile.coord == driver && src == expected[1].jump;
            }, stop, nullptr, nullptr, allowance, [&](Tile &tile) { return tile.coord == driver; },
            Engine::moving_trunk, {}, {}, {}, nullptr, {}, nullptr, {}, &work_left);
    });
    require(routed.success, "no moving Takeoff after " + std::to_string(routed.expansions_used) +
                            " reverse placement states");
    require(allowance - work_left == routed.expansions_used,
            "the short and deep passes did not charge the same scan allowance");
    expectPath(routed.fragments, expected);
    mesh.store(task, std::move(routed.fragments));
    mesh.audit();
    return routed.expanded;
}

// Find the three-JUMP LOCAL relay from both a distant hint and a previously rejected nearby position.
// Called by case837() to exercise the placed sink and movable driver.
// Each corridor layer needs its own physical JUMPs and the DST that feeds each outgoing lane.
void checkShortRelayBeforeDeepCorridor(bool rejected_placement_near_sink)
{
    using namespace fpga;
    Mesh mesh(18, 10);
    constexpr Coord source{1, 4}, relay{7, 5}, fork{14, 4}, sink{15, 4};
    constexpr int terminal_dst = 70, relay_dst = 85, corridor_dst = 90, bridge = 51;
    const auto task = connection(mesh, source, sink);
    const auto from_driver = mesh.jump(source, relay, output_local, relay_dst, 14, true);
    const auto to_fork = mesh.jump(relay, fork, relay_dst, relay_dst, 14);
    const auto to_sink = mesh.jump(fork, sink, corridor_dst, terminal_dst, 2);
    mesh.arc(fork, CB_NODE_DST, relay_dst, CB_NODE_LOCAL, bridge);
    mesh.arc(fork, CB_NODE_LOCAL, bridge, CB_NODE_SRC, to_sink.jump);
    Route expected{mesh.pin(source, output_local, true), from_driver, to_fork, to_sink};
    mesh.ground(expected, sink, terminal_dst);

    for (int x = 7; x < fork.x; ++x)
        mesh.jump({x, 4}, {x + 1, 4}, corridor_dst, corridor_dst, 2);
    for (int x = 0; x < 7; ++x)
        for (int lane = 0; lane < 8; ++lane)
        {
            const int arrival = x == 6 ? corridor_dst : corridor_dst + lane;
            const auto edge = mesh.jump({x, 4}, {x + 1, 4}, corridor_dst, arrival, lane);
            for (int predecessor = 1; predecessor < 8; ++predecessor)
                mesh.arc({x, 4}, CB_NODE_DST, corridor_dst + predecessor, CB_NODE_SRC, edge.jump);
        }
    mesh.finalize();
    const Coord source_hint = rejected_placement_near_sink ? fork : source;
    const size_t allowance = rejected_placement_near_sink ? pnr::route_detail::initial_moving_placement_states
                                                         : 32768;
    require(traceDriverPlacement(mesh, task, expected, source_hint, allowance) < 32,
            "the short reverse scan spent its work in a corridor without a legal Takeoff");
}

// Route a legal placement that needs more JUMPs than the first pass permits.
// Called by case837() to verify the shared-budget fallback.
void checkDeepPlacementRemainsAvailable()
{
    Mesh mesh(16, 10);
    constexpr Coord source{1, 3}, sink{13, 3};
    const auto task = connection(mesh, source, sink);
    const auto expected = mesh.line({source, {2, 3}, {3, 3}, {4, 3}, {5, 3}, {6, 3},
                                    {7, 3}, {8, 3}, {9, 3}, {10, 3}, {11, 3}, {12, 3}, sink});
    mesh.finalize();
    require(traceDriverPlacement(mesh, task, expected, source) > 12,
            "the scan did not deepen after reaching the initial hop limit");
}

// Keep the two-JUMP pass available for a later Takeoff after an early decoy.
// Called by case837() to reproduce the occupied Landing placement scan.
// The decoy needs distinct DST-to-SRC arcs so they can exhaust the same budget independently.
void checkTakeoffBeforeChargingBeyondHopLimit()
{
    using namespace fpga;
    Mesh mesh(10, 10);
    constexpr Coord old_driver{1, 4}, new_driver{7, 5}, approach{7, 4}, sink{8, 4};
    constexpr Coord decoy{6, 4};
    constexpr int terminal_dst = 70, takeoff_dst = 71, decoy_dst = 32;
    const auto task = connection(mesh, new_driver, sink);
    const auto first = mesh.jump(new_driver, approach, output_local, takeoff_dst, 0, true);
    const auto last = mesh.jump(approach, sink, takeoff_dst, terminal_dst);
    Route expected{mesh.pin(new_driver, output_local, true), first, last};
    mesh.ground(expected, sink, terminal_dst);

    const auto decoy_jump = mesh.jump(decoy, approach, 80, decoy_dst);
    mesh.arc(approach, CB_NODE_DST, decoy_dst, CB_NODE_SRC, last.jump);
    for (int dst = 81; dst <= 128; ++dst)
        mesh.arc(decoy, CB_NODE_DST, dst, CB_NODE_SRC, decoy_jump.jump);
    mesh.finalize();

    // Accept the exact Takeoff at the only legal position.
    // Called by TraceRouteBackward through RouteEndpoints.
    const pnr::BackwardTakeoffProbe probe = [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
    {
        choice.local = output_local;
        return tile.coord == new_driver && src == first.jump;
    };
    pnr::RouteEndpoints endpoints;
    endpoints.driver_probe = &probe;
    endpoints.placement_allowed = [&](Tile &tile) { return tile.coord == new_driver; };
    size_t remaining = 32;
    const pnr::BackwardTakeoffCancel stop = [&] { return mesh.router.routeStageSearchCancelled(); };
    endpoints.search_cancel = &stop;
    pnr::TraceRouteBackward trace;
    trace.docking = &endpoints;
    trace.engine = Engine::moving_trunk;
    trace.max_expansions = remaining;
    trace.moving_work_left = &remaining;
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 16);
    auto &target = mesh.tile(sink);
    const auto landing = pnr::RouteEndpoints::compactIngress(target, input_local, {terminal_dst, -1, -1});
    auto route = runIsolatedMovingTrace(mesh.router, task.net_name, [&]
    {
        return trace.visitBackward(target, NodeMask{0, 1} << input_local, old_driver, index, nullptr,
                               &landing, {}, nullptr, 2);
    });
    require(route.success, "two-JUMP placement exhausted " + std::to_string(route.expansions_used) + " states");
    require(route.expansions_used == 3 && remaining == 29,
            "a predecessor beyond the two-JUMP pass consumed a placement state");
    expectPath(route.fragments, expected);
    mesh.store(task, std::move(route.fragments));
    mesh.audit();
}

} // namespace

// Verify the short reverse placement scan, its hop limit and its deeper fallback.
// Called by runRoutingEngineRegression() for 8.37_moving_trunks_check_short_reverse_placement.
void case837()
{
    checkShortRelayBeforeDeepCorridor(false);
    checkShortRelayBeforeDeepCorridor(true);
    checkDeepPlacementRemainsAvailable();
    checkTakeoffBeforeChargingBeyondHopLimit();
}

} // namespace routing_engines
