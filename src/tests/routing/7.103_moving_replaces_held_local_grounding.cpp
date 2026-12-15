#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

static void checkHeldLocalGrounding(bool bypass, bool reserve_incumbent_prefix)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord owner_source{4, 2}, common{4, 4}, disconnected{2, 4};
    constexpr int arrival = 32, first_cut = 52, second_cut = 37;
    auto request = connection(mesh, common, common);
    auto &owner_driver = mesh.cell(owner_source, "incumbent_driver", {{"O", true}});
    auto &owner_sink = mesh.cell(common, "incumbent_sink", {{"I1", false}});
    const auto owner = mesh.task(mesh.net(owner_driver, "O", owner_sink, "I1", "incumbent"),
                                 owner_driver, owner_sink, "I1");
    const auto arc = [&](CBNodeNameType from_type, int from, CBNodeNameType to_type, int to)
    {
        mesh.arc(common, from_type, from, to_type, to);
        Wire wire;
        wire.type = Wire::WIRE_ROUTE_EDGE;
        wire.from = wire.to = common;
        wire.from_node_type = from_type;
        wire.from_node = from;
        wire.to_node_type = to_type;
        wire.to_node = to;
        return wire;
    };
    // Install the exact typed arcs used by both inputs on the shared Crossbar.
    // Called for the incumbent, its alternate and the held request in checkHeldLocalGrounding().
    Route incumbent{mesh.pin(owner_source, output_local, true),
        mesh.jump(owner_source, common, output_local, arrival, 0, true),
        arc(CB_NODE_DST, arrival, CB_NODE_JOINT, 14),
        arc(CB_NODE_JOINT, 14, CB_NODE_JOINT, 0),
        arc(CB_NODE_JOINT, 0, CB_NODE_JOINT, 19),
        arc(CB_NODE_JOINT, 19, CB_NODE_JOINT, 5)};
    Route alternate = incumbent;
    if (bypass)
    {
        alternate.push_back(arc(CB_NODE_JOINT, 5, CB_NODE_LOCAL, secondary_local));
        alternate.push_back(mesh.pin(common, secondary_local, false));
    }
    incumbent.push_back(arc(CB_NODE_JOINT, 5, CB_NODE_JOINT, first_cut));
    incumbent.push_back(arc(CB_NODE_JOINT, first_cut, CB_NODE_JOINT, second_cut));
    incumbent.push_back(arc(CB_NODE_JOINT, second_cut, CB_NODE_JOINT, 17));
    incumbent.push_back(arc(CB_NODE_JOINT, 17, CB_NODE_JOINT, 3));
    incumbent.push_back(arc(CB_NODE_JOINT, 3, CB_NODE_LOCAL, secondary_local));
    incumbent.push_back(mesh.pin(common, secondary_local, false));
    const Route expected{mesh.pin(common, output_local, true),
        arc(CB_NODE_LOCAL, output_local, CB_NODE_JOINT, first_cut),
        arc(CB_NODE_JOINT, first_cut, CB_NODE_JOINT, second_cut),
        arc(CB_NODE_JOINT, second_cut, CB_NODE_LOCAL, input_local),
        mesh.pin(common, input_local, false)};
    if (!reserve_incumbent_prefix)
    {
        constexpr int unrelated_output = 180, alternative_arrival = 80;
        mesh.jump(disconnected, common, unrelated_output, alternative_arrival, 0, true);
        mesh.arc(common, CB_NODE_DST, alternative_arrival, CB_NODE_LOCAL, input_local);
    }

    mesh.finalize();
    mesh.store(owner, incumbent);
    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    pnr::RouteDesign::ActiveRouteRequest enclosing(router, request, false);
    const bool should_reconnect = bypass && !reserve_incumbent_prefix;
    require(router.reconnectPlacedConnection(request, MovingForwardProbe::protected_endpoint) == should_reconnect,
            should_reconnect ? "the held local route missed the replaceable JOINT chain"
                             : "the held local route displaced an incumbent without a legal replacement");
    require(router.routeTaskIsComplete(request) == should_reconnect &&
            router.route_stats.preempt_success == (should_reconnect ? 1 : 0),
            "the held local proof published the wrong set of routes");
    const auto expect_nodes = [&](const Task &task, const Route &path)
    {
        const auto &actual = mesh.route(task);
        expectPath(actual, path);
        require(std::ranges::equal(actual, path, [](const Wire &left, const Wire &right)
        {
            return left.type == right.type && left.from_node_type == right.from_node_type &&
                left.to_node_type == right.to_node_type && left.from_node == right.from_node &&
                left.to_node == right.to_node;
        }), "the local proof selected the wrong typed JOINTs");
    };
    // Check the exact physical nodes on both sides of the replacement.
    // Called for the incumbent in every fixture and for the held request on success.
    expect_nodes(owner, should_reconnect ? alternate : incumbent);
    if (should_reconnect)
        expect_nodes(request, expected);
    require(request.from->coord == common && request.to->coord == common && owner_sink.coord == common,
            "the local Grounding proof moved a placed endpoint");
    mesh.audit();
}
// Prove or refuse a held local route whose two occupied JOINTs belong to one live input.
// Called by case7103() with a usable bypass, an absent bypass and a reserved bypass.

void case7103()
{
    checkHeldLocalGrounding(true, false);
    checkHeldLocalGrounding(false, false);
    checkHeldLocalGrounding(true, true);
}
// Verify that a held local connection changes leases only after its incumbent can reconnect.
// Called by runRoutingEngineRegression() for 7.103_moving_replaces_held_local_grounding.

} // namespace routing_engines
