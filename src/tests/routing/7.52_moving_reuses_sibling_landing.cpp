#include "Mesh.h"
#include "RouteHelpers.h"

namespace routing_engines
{

static void checkSiblingLanding(bool same_driver)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{2, 5}, other_source{2, 4}, sink_tile{4, 5};
    constexpr int first_joint = 45, second_joint = 60;
    auto &driver = mesh.cell(source, "branch_driver", {{"O", true}});
    auto &foreign = mesh.cell(other_source, "foreign_driver", {{"O", true}});
    auto &sibling = mesh.cell(sink_tile, "routed_sink", {{"I0", false}});
    auto &sink = mesh.cell(sink_tile, "moved_sink", {{"I1", false}}, false, "LUT6", 7);
    mesh.tile(sink_tile).tile_type->pin_map.nodes[{"LUT6", "I1", 7}].setBit(secondary_local);
    auto &seed_net = mesh.net(driver, "O", sibling, "I0", "seed");
    auto &request_driver = same_driver ? driver : foreign;
    auto &request_net = mesh.net(request_driver, "O", sink, "I1", "request");
    const auto seed = mesh.task(seed_net, driver, sibling);
    auto request = mesh.task(request_net, request_driver, sink, "I1");
    Route original{mesh.pin(source, output_local, true),
                   mesh.jump(source, sink_tile, output_local, anchor_node, 0, true)};
    mesh.arc(sink_tile, CB_NODE_DST, anchor_node, CB_NODE_JOINT, first_joint);
    mesh.arc(sink_tile, CB_NODE_JOINT, first_joint, CB_NODE_JOINT, second_joint);
    mesh.arc(sink_tile, CB_NODE_JOINT, second_joint, CB_NODE_LOCAL, input_local);
    mesh.arc(sink_tile, CB_NODE_JOINT, second_joint, CB_NODE_LOCAL, secondary_local);
    Wire terminal;
    terminal.from = terminal.to = sink_tile;
    terminal.local = anchor_node;
    terminal.joint = second_joint;
    terminal.joint2 = first_joint;
    terminal.pos = 1;
    original.push_back(terminal);
    original.push_back(mesh.pin(sink_tile, input_local, false));
    mesh.finalize();
    mesh.store(seed, original);

    auto &router = mesh.router;
    router.moving_stage = true;
    auto &crossbar = mesh.tile(sink_tile);
    require(pnr::route_detail::routeTileInputNodes(crossbar, sink, "I1").testBit(secondary_local),
            "the fixture does not map the moved input to its separate LOCAL");
    require(!crossbar.cb.local_busy.nodes.testBit(secondary_local),
            "the fixture has already leased the moved input LOCAL");
    require(router.sourceTreeHasCompleteExit(driver, "O"),
            "the fixture did not register the sibling's complete source route");
    require(router.reuseMovedConnection(request) == same_driver,
            "Moving missed usable sibling Landing or borrowed a different driver's route");
    require(router.routeTaskIsComplete(request) == same_driver,
            "Moving reported the wrong completion for the new input");
    if (same_driver)
    {
        auto expected = original;
        expected.back() = mesh.pin(sink_tile, secondary_local, false);
        const auto &route = mesh.route(request);
        expectPath(route, expected);
        require(route.size() == 2 && route.front().type == Wire::WIRE_FORK &&
                route.front().to_node_type == CB_NODE_JOINT && route.front().to_node == second_joint &&
                !route.front().owns_dst && !route.back().shared,
                "the new branch must share the existing JOINTs and own its separate LOCAL");
    }
    expectPath(mesh.route(seed), original);
    mesh.audit();
}
// Share a completed sibling's terminal chain with a different LOCAL on the same Tile.
// Called by case752() for both matching and foreign drivers.

void case752()
{
    checkSiblingLanding(true);
    checkSiblingLanding(false);
}
// Check that Moving can attach to a sibling Landing without releasing its route.
// Called by runRoutingEngineRegression() for 7.52_moving_reuses_sibling_landing.

} // namespace routing_engines
