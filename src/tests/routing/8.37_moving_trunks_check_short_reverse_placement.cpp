#include "Mesh.h"

namespace routing_engines
{
namespace
{

size_t traceDriverPlacement(Mesh &mesh, const Task &task, const Route &expected)
{
    using namespace fpga;
    const Coord driver = expected.front().from;
    const Coord sink = expected.back().to;
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 16);
    constexpr size_t allowance = 32768;
    size_t work_left = allowance;
    auto routed = pnr::traceBackwardToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
        driver, index, [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
        {
            choice.local = output_local;
            return tile.coord == driver && src == expected[1].jump;
        }, {}, nullptr, nullptr, allowance, [&](Tile &tile) { return tile.coord == driver; },
        Engine::moving_trunk, {}, {}, {}, nullptr, {}, nullptr, {}, &work_left);
    require(routed.success, "no moving Takeoff after " + std::to_string(routed.expansions_used) +
                            " reverse placement states");
    require(allowance - work_left == routed.expansions_used,
            "the short and deep passes did not charge the same scan allowance");
    expectPath(routed.fragments, expected);
    mesh.store(task, std::move(routed.fragments));
    mesh.audit();
    return routed.expanded;
}
// Trace from the held sink into the one legal driver position and audit the committed route.
// Called by the short relay and deep placement checks in case837().

void checkShortRelayBeforeDeepCorridor()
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
    require(traceDriverPlacement(mesh, task, expected) < 32,
            "the short reverse scan spent its work in a corridor without a legal Takeoff");
}
// Find a three-JUMP route with a LOCAL relay before deepening a disconnected direct corridor.
// Called by case837() to exercise the placed sink and movable driver.
// Each corridor layer needs its own physical JUMPs and the DST that feeds each outgoing lane.

void checkDeepPlacementRemainsAvailable()
{
    Mesh mesh(16, 10);
    constexpr Coord source{1, 3}, sink{13, 3};
    const auto task = connection(mesh, source, sink);
    const auto expected = mesh.line({source, {2, 3}, {3, 3}, {4, 3}, {5, 3}, {6, 3},
                                    {7, 3}, {8, 3}, {9, 3}, {10, 3}, {11, 3}, {12, 3}, sink});
    mesh.finalize();
    require(traceDriverPlacement(mesh, task, expected) > 12,
            "the scan did not deepen after reaching the initial hop limit");
}
// Route a legal placement that needs more JUMPs than the first pass permits.
// Called by case837() to verify the shared-budget fallback.

} // namespace

void case837()
{
    checkShortRelayBeforeDeepCorridor();
    checkDeepPlacementRemainsAvailable();
}
// Verify both the short reverse placement scan and its deeper fallback.
// Called by runRoutingEngineRegression() for 8.37_moving_trunks_check_short_reverse_placement.

} // namespace routing_engines
