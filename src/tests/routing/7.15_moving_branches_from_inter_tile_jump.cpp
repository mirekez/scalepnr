#include "Mesh.h"
#include "RouteDesign.h"

namespace routing_engines
{
namespace
{

void checkInterTileLanding(bool relocate, bool bridged)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{1, 4}, transit{4, 4}, branch{5, 4}, healthy_sink{6, 6};
    const Coord old{9, 4}, selected{7, 4};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &healthy = mesh.cell(healthy_sink, "healthy", {{"I0", false}});
    auto &sink = mesh.cell(relocate ? old : selected, "sink", {{"I0", false}}, true);
    driver.outline.fixed = healthy.outline.fixed = true;
    mesh.packable(selected);
    auto &net = mesh.net(driver, "O", healthy, "I0", "signal");
    mesh.net(driver, "O", sink, "I0", "signal");
    const auto stable = mesh.task(net, driver, healthy);
    auto pending = mesh.task(net, driver, sink);
    pending.fanout = true;

    constexpr int branch_landing = 35;
    constexpr int self_landing = 36;
    const auto invalid_landing = mesh.jump(transit, transit, landing_node, self_landing, 1);
    mesh.arc(transit, CB_NODE_DST, self_landing, CB_NODE_LOCAL, input_local);
    const auto retained_landing = mesh.jump(transit, branch, landing_node, branch_landing,
                                            0, false, bridged ? 11 : -1);
    Route trunk{mesh.pin(source, output_local, true),
                mesh.jump(source, transit, output_local, landing_node, 0, true),
                retained_landing};
    Route expected = trunk;
    trunk.push_back(mesh.jump(branch, healthy_sink, branch_landing));
    mesh.ground(trunk, healthy_sink, landing_node);
    expected.push_back(mesh.jump(branch, selected, branch_landing));
    mesh.ground(expected, selected, landing_node);
    mesh.finalize();
    require(Device::current().resolveJumpTargets(mesh.tile(transit), invalid_landing.jump).empty(),
            "the same-Tile SRC resolved to a different DST in its own Tile");
    mesh.store(stable, trunk);

    mesh.router.moving_stage = true;
    std::string reason;
    const bool complete = relocate
        ? mesh.router.moveSinkAndReconnect(pending, nullptr, &pending, &reason)
        : pnr::route_detail::traceMovingConnection(mesh.router, pending);
    require(complete, "Moving missed the retained inter-Tile landing: " + reason);
    require(sink.coord == selected, "Moving selected a different destination placement");
    const auto &completed = mesh.route(pending);
    require(completed.size() == expected.size() &&
                completed[2].from == transit && completed[2].to == branch,
            "the Fanout omitted the inter-Tile jump from its shared prefix");
    expectPath(completed, expected);
    expectPath(mesh.route(stable), trunk);
    mesh.audit();
}
// Finish from the retained inter-Tile arrival and reject a synthetic self-landing.
// Called by case715() for fixed and relocatable sinks with direct and JOINT approaches.

} // namespace

void case715()
{
    checkInterTileLanding(true, false);
    checkInterTileLanding(false, false);
    checkInterTileLanding(true, true);
    checkInterTileLanding(false, true);
}
// Exercise the source-connected inter-Tile branch through both Moving entry points.
// Called by runRoutingEngineRegression() for 7.15_moving_branches_from_inter_tile_jump.

} // namespace routing_engines
