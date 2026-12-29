#include "Mesh.h"
#include "RouteMoving.h"

namespace routing_engines
{
static void checkTriggerIsland(bool connected)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, entry{3, 4}, retained{5, 4}, near{7, 4}, alternate{1, 6}, old{9, 4};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(old, "sink", {{"I0", false}}, true);
    driver.outline.fixed = true;
    mesh.packable(near);
    mesh.packable(alternate);
    auto &net = mesh.net(driver, "O", sink, "I0", "trigger");
    auto task = mesh.task(net, driver, sink);
    Route partial;
    if (connected)
        partial = {mesh.pin(source, output_local, true), mesh.jump(source, entry, output_local, anchor_node, 0, true)};
    partial.push_back(mesh.jump(entry, retained, anchor_node));
    Route expected = partial;
    expected.push_back(mesh.jump(retained, near, anchor_node));
    mesh.ground(expected, near, anchor_node);
    const auto direct = mesh.line({source, alternate});
    mesh.finalize();
    const auto id = mesh.store(task, partial);
    // The final compact JUMP has no following hop to lease its arrival.
    mesh.tile(retained).cb.dst_busy.nodes.setBit(anchor_node);
    require(!mesh.router.routeTaskIsComplete(task) &&
            pnr::route_detail::movingConnectedPrefixSize(net.routes[id]) == (connected ? partial.size() : 0),
            "unexpected trigger connectivity at entry");
    mesh.audit();

    mesh.router.moving_stage = true;
    std::string reason;
    const bool routed = mesh.router.moveSinkAndReconnect(task, nullptr, &task, &reason);
    require(routed, reason);
    require(sink.coord == (connected ? near : alternate) && mesh.router.routeTaskIsComplete(task),
            "Moving used the isolated JUMP as a signal source or lost a connected prefix");
    expectPath(mesh.route(task), connected ? expected : direct);
    require(mesh.tile(retained).cb.dst_busy.nodes.testBit(anchor_node) == connected &&
            mesh.tile(entry).cb.src_busy.nodes.testBit(partial.back().jump) == connected,
            "the interior JUMP leases disagree with the installed path");
    mesh.audit();
}
// Compare sink relocation from a connected prefix with relocation around an isolated JUMP.
// Called by case7125() with and without a Takeoff feeding the retained JUMP.

void case7125()
{
    checkTriggerIsland(true);
    checkTriggerIsland(false);
}
// Require the trigger to have a physical path from the driver before extending it.
// Called by runRoutingEngineRegression() for 7.125_moving_skips_disconnected_trigger_jump.
} // namespace routing_engines
