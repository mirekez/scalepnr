#include "Mesh.h"

namespace routing_engines
{
namespace
{

size_t rejectedBridgeWork(int bridge_count)
{
    using namespace fpga;
    Mesh mesh(18, 12);
    constexpr Coord source{1, 4}, departure{4, 4}, approach{9, 4}, sink{10, 4};
    constexpr int first_joint = 40, disconnected_dst = 73, terminal_dst = 74;
    auto task = connection(mesh, source, sink);
    mesh.jump(source, departure, output_local, anchor_node, 0, true);
    const auto jump = mesh.jump(departure, approach, anchor_node, anchor_node, 0,
                                false, first_joint);
    for (int joint = first_joint + 1; joint < first_joint + bridge_count; ++joint)
    {
        mesh.arc(departure, CB_NODE_DST, anchor_node, CB_NODE_JOINT, joint);
        mesh.arc(departure, CB_NODE_JOINT, joint, CB_NODE_SRC, jump.jump);
    }

    mesh.arc(approach, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, 90);
    mesh.jump(approach, sink, disconnected_dst, terminal_dst, 0);
    mesh.arc(sink, CB_NODE_DST, terminal_dst, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    Route route;
    const auto before = work(Engine::backward_join);
    require(!fixedTrace(mesh, task, source, output_local, route),
            "the unrelated arrival was used to ground the forward route");
    mesh.audit();
    return work(Engine::backward_join) - before;
}
// Measure the reverse work after a Forward JUMP with one or more equivalent bridges.
// Called by case323() for both bridge counts.
// Each alternate JOINT needs its own pair of directed arcs to the shared SRC.

void checkReturningLanding()
{
    using namespace fpga;
    Mesh mesh(18, 12);
    constexpr Coord source{1, 4}, departure{4, 4}, approach{9, 4}, sink{10, 4};
    constexpr int first_joint = 40, second_joint = 41, return_dst = 74;
    auto task = connection(mesh, source, sink);
    const auto takeoff = mesh.jump(source, departure, output_local, anchor_node, 0, true);
    auto outward = mesh.jump(departure, approach, anchor_node, anchor_node, 0,
                             false, first_joint);
    mesh.arc(departure, CB_NODE_DST, anchor_node, CB_NODE_JOINT, second_joint);
    mesh.arc(departure, CB_NODE_JOINT, second_joint, CB_NODE_SRC, outward.jump);
    outward.joint = second_joint;
    const auto back = mesh.jump(approach, departure, anchor_node, return_dst, 0);
    const auto finish = mesh.jump(departure, sink, return_dst, anchor_node, 0,
                                  false, first_joint);
    Route expected{mesh.pin(source, output_local, true), takeoff, outward, back, finish};
    mesh.ground(expected, sink, anchor_node);
    mesh.finalize();

    // Resume at the retained DST after the direct exit has already been tried.
    // The returning branch must still be able to use that exit on the second visit.
    Route prefix{expected.front(), takeoff};
    require(pnr::commitPreparedRoute(prefix), "cannot lease the retained Takeoff");
    NodeMask tried;
    tried.setBit(finish.jump);
    NodeMask pins;
    pins.setBit(input_local);
    bool complete = false;
    Route route;
    require(pnr::route_detail::traceFixedConnection(mesh.tile(departure), mesh.tile(sink), anchor_node,
                *task.to, task.to_port, route, 80, true, {}, &complete, &mesh.router.route_stats,
                &mesh.router, task.net, true, task.from, task.from_port, task.net_name, pins,
                false, nullptr, false, false, &tried, prefix) && complete,
            "Landing failed after returning to the Forward departure Crossbar");
    const auto &leased = mesh.tile(departure).cb.joint_busy.nodes;
    require(leased.testBit(first_joint) && leased.testBit(second_joint),
            "the route did not use a different JOINT on each visit to the departure Crossbar");
    fpga::releaseRouteLeases(route);
    fpga::releaseRouteLeases(prefix);
    route.insert(route.begin(), prefix.begin(), prefix.end());
    expectPath(route, expected);
    mesh.audit();
}
// Require a second JOINT chain when Landing needs the first JOINT on a return hop.
// Called by case323() after checking a disconnected suffix that never returns.

} // namespace

void case323()
{
    const auto single_bridge = rejectedBridgeWork(1);
    require(single_bridge > 0 && rejectedBridgeWork(6) == single_bridge,
            "Landing repeated after changing an internal bridge in an unvisited Crossbar");
    checkReturningLanding();
}
// Skip equivalent Forward bridges while preserving a bridge that changes the Landing result.
// Called by runRoutingEngineRegression() for 3.23_landing_skips_equivalent_departure_bridges.

} // namespace routing_engines
