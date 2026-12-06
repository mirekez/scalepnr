#include "Mesh.h"

namespace routing_engines
{

void case311()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, rejected{4, 4}, relay{5, 4}, sink{9, 4};
    auto task = connection(mesh, source, sink);
    const auto first = mesh.jump(source, rejected, output_local, landing_node, 0, true);
    mesh.arc(rejected, CB_NODE_DST, landing_node, CB_NODE_LOCAL, 201);
    auto expected = mesh.line({source, relay, sink}, output_local, input_local, 2);
    auto &driver_crossbar = *mesh.tile(source).cb_type;
    const int relay_src = expected[1].jump;
    const auto relay_landing = driver_crossbar.dst_by_src.get(relay_src).front();
    driver_crossbar.dst_by_src[first.jump].push_back(relay_landing);
    driver_crossbar.local_src[output_local].nodes.clearBit(relay_src);
    expected[1].jump = expected[1].route_jump = first.jump;

    constexpr int first_lane_dst = 100, lanes = 12, decoy_dst = 70;
    mesh.jump({9, 5}, sink, first_lane_dst, decoy_dst, 3);
    mesh.arc(sink, CB_NODE_DST, decoy_dst, CB_NODE_LOCAL, input_local);
    for (int x = 3; x < 9; ++x)
        for (int exit = 0; exit < lanes; ++exit)
        {
            const auto edge = mesh.jump({x, 5}, {x + 1, 5},
                                        first_lane_dst + exit, first_lane_dst + exit, exit);
            for (int entry = 0; entry < lanes; ++entry)
                mesh.arc({x, 5}, CB_NODE_DST, first_lane_dst + entry, CB_NODE_SRC, edge.jump);
        }
    mesh.finalize();

    const NodeMask pins = NodeMask{0, 1} << input_local;
    size_t allowance = pnr::route_detail::full_search_states_per_hop + 128;
    Route route;
    bool complete = false;
    const bool routed = pnr::route_detail::traceFixedConnection(
        mesh.tile(source), mesh.tile(sink), output_local, *task.to, task.to_port,
        route, 80, false, {}, &complete, &mesh.router.route_stats, &mesh.router,
        task.net, false, task.from, task.from_port, task.net_name, pins,
        false, nullptr, false, false, nullptr, {}, &allowance);
    require(routed && complete && allowance > 0,
            "the first Grounding approach spent the later arrival's allowance");
    fpga::releaseRouteLeases(route);
    route.insert(route.begin(), expected.front());
    expectPath(route, expected);
    mesh.audit();
}
// Verify that one busy reverse approach leaves budget for a later, physically reachable landing.
// Called by runRoutingEngineRegression() for 3.11_grounding_preserves_later_approach.

} // namespace routing_engines
