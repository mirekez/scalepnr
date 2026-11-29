#include "Mesh.h"
#include "TraceRouteForward.h"

namespace routing_engines
{

// Reject a third Tile entrance and route a sibling through the same Tile on its second entrance.
// Called by runRoutingEngineRegression() for 2.2_trace_forward_tile_visits.
void case22TileVisits()
{
    using namespace fpga;
    Mesh mesh;
    const Coord hub{1, 1}, first_relay{2, 2}, loop_relay{3, 3};
    const Coord exit{4, 1}, approach{8, 5}, sink{9, 8};
    constexpr int second_arrival = 33;
    constexpr int third_arrival = 34;
    auto task = connection(mesh, hub, sink);

    Route expected{mesh.pin(hub, output_local, true),
                   mesh.jump(hub, first_relay, output_local, landing_node, 0, true),
                   mesh.jump(first_relay, hub, landing_node, second_arrival)};
    mesh.jump(hub, loop_relay, second_arrival);
    mesh.jump(loop_relay, hub, landing_node, third_arrival);
    mesh.jump(hub, approach, third_arrival, third_arrival);
    mesh.jump(approach, sink, third_arrival);

    expected.push_back(mesh.jump(hub, exit, second_arrival));
    expected.push_back(mesh.jump(exit, approach, landing_node));
    expected.push_back(mesh.jump(approach, sink, landing_node));
    Route terminal;
    mesh.ground(terminal, sink, landing_node);
    expected.insert(expected.end(), terminal.begin(), terminal.end());
    mesh.finalize();

    pnr::Docking docking;
    docking.sink = [&](Tile &tile, int dst, bool, Route &input)
    {
        if (tile.coord != sink || dst != landing_node)
            return false;
        input = terminal;
        return true;
    };

    pnr::TraceRouteForward trace;
    trace.docking = &docking;
    require(trace.run(&mesh.tile(hub), CB_NODE_LOCAL, output_local, sink, 0),
            "trace lost the sibling continuation after refusing the third Tile entrance");
    require(trace.tile_visit_rejects == 1, "trace entered the hub a third time");
    expectPath(trace.fragments, expected);
    require(mesh.tile(hub).route_visits == 0, "trace leaked the hub's visit count");

    mesh.router.complete_routes_only = true;
    require(mesh.router.routeNetTask(task), "routeNetTask lost the valid second entrance");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}

} // namespace routing_engines
