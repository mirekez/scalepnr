#include "Mesh.h"
#include "RouteDesign.h"

namespace routing_engines
{
namespace
{

// Finish a Fanout from the retained DST of a physical jump within one Crossbar.
// Called by case715() for both Moving entry points and compact and typed routes.
void checkSameCrossbarLanding(bool relocate, bool typed)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{1, 4}, branch{4, 4}, healthy_sink{6, 6};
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
    Route trunk{mesh.pin(source, output_local, true),
                mesh.jump(source, branch, output_local, landing_node, 0, true)};
    auto internal_jump = mesh.jump(branch, branch, landing_node, branch_landing);
    if (typed)
    {
        Wire departure;
        departure.type = Wire::WIRE_ROUTE_EDGE;
        departure.from = departure.to = branch;
        departure.from_node_type = CB_NODE_DST;
        departure.from_node = landing_node;
        departure.to_node_type = CB_NODE_SRC;
        departure.to_node = internal_jump.jump;
        trunk.push_back(departure);
        Wire arrival;
        arrival.type = Wire::WIRE_ROUTE_EDGE;
        arrival.from = arrival.to = branch;
        arrival.from_node_type = CB_NODE_SRC;
        arrival.from_node = internal_jump.jump;
        arrival.to_node_type = CB_NODE_DST;
        arrival.to_node = branch_landing;
        arrival.owns_dst = false;
        trunk.push_back(arrival);
    }
    else
    {
        internal_jump.owns_landing = false;
        trunk.push_back(internal_jump);
    }
    Route expected = trunk;
    trunk.push_back(mesh.jump(branch, healthy_sink, branch_landing));
    mesh.ground(trunk, healthy_sink, landing_node);
    expected.push_back(mesh.jump(branch, selected, branch_landing));
    mesh.ground(expected, selected, landing_node);
    mesh.finalize();
    mesh.store(stable, trunk);

    mesh.router.moving_stage = true;
    std::string reason;
    const bool complete = relocate
        ? mesh.router.moveUnfinishedCell(pending, nullptr, &pending, &reason)
        : pnr::route_detail::traceMovingConnection(mesh.router, pending);
    require(complete, "Moving missed the retained same-Crossbar landing: " + reason);
    require(sink.coord == selected, "Moving selected a different destination placement");
    const auto &completed = mesh.route(pending);
    require(completed.size() == expected.size() &&
                completed[expected.size() - 4].to == branch,
            "the Fanout omitted the same-Crossbar jump from its shared prefix");
    expectPath(completed, expected);
    expectPath(mesh.route(stable), trunk);
    mesh.audit();
}

} // namespace

// Use a same-Crossbar jump as a source-connected branch for both Moving destination paths.
// Called by runRoutingEngineRegression() for 7.15_moving_branches_from_intra_crossbar_jump.
void case715()
{
    checkSameCrossbarLanding(true, false);
    checkSameCrossbarLanding(false, false);
    checkSameCrossbarLanding(true, true);
    checkSameCrossbarLanding(false, true);
}

} // namespace routing_engines
