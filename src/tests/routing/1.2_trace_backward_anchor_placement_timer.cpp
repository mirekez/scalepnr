#include "Mesh.h"

#include <chrono>
#include <thread>

namespace routing_engines
{
namespace
{

// Separate Moving placement time from the Backward budget at a marked or busy DST.
// Called by case12AnchorPlacementTimer() for both reverse anchor checks.
void checkAnchorPlacementTimer(bool occupied)
{
    using namespace fpga;
    using namespace std::chrono_literals;
    Mesh mesh;
    constexpr Coord source{1, 4}, blocker{4, 4}, relay{6, 4}, sink{8, 4};
    constexpr int occupied_dst = 70, driver_dst = 71;
    const auto request = connection(mesh, source, sink);
    const auto incumbent = connection(mesh, blocker, relay);
    Route expected{mesh.pin(source, output_local, true),
                   mesh.jump(source, relay, output_local, driver_dst, 0, true),
                   mesh.jump(relay, sink, driver_dst, anchor_node)};
    mesh.ground(expected, sink, anchor_node);
    Route incumbent_path{mesh.pin(blocker, output_local, true),
                         mesh.jump(blocker, relay, output_local, occupied_dst, 0, true)};
    mesh.ground(incumbent_path, relay, occupied_dst);
    if (occupied)
        mesh.arc(relay, CB_NODE_DST, occupied_dst, CB_NODE_SRC, expected[2].jump);
    mesh.finalize();
    mesh.store(incumbent, incumbent_path);
    if (!occupied)
        mesh.tile(relay).cb.dst_deadend.nodes.setBit(driver_dst);

    const Coord slow_placement = occupied ? blocker : source;
    bool delayed = false;
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    // Accept the selected driver and delay its first anchor-related placement query.
    // Passed to visitBackwardTraceToTakeoff() as the driver probe and placement callback.
    auto traced = pnr::visitBackwardTraceToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
        source, index, [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
        {
            choice.local = output_local;
            return tile.coord == source && src == expected[1].jump;
        }, {}, nullptr, nullptr, 32, [&](Tile &tile)
        {
            if (tile.coord == slow_placement && !delayed)
            {
                delayed = true;
                std::this_thread::sleep_for(1100ms);
            }
            return true;
        }, Engine::moving_trunk);
    require(delayed && traced.success, "the Moving trace did not reach its free Takeoff after checking a anchor");
    traced.fragments.insert(traced.fragments.begin(), expected.front());
    mesh.store(request, std::move(traced.fragments));
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(incumbent), incumbent_path);
    mesh.audit();
}

} // namespace

// Verify that both anchor placement checks preserve the root Backward budget.
// Called by runRoutingEngineRegression() for 1.2_trace_backward_anchor_placement_timer.
void case12AnchorPlacementTimer()
{
    checkAnchorPlacementTimer(false);
    checkAnchorPlacementTimer(true);
}

} // namespace routing_engines
