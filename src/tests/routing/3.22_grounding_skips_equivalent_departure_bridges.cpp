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
    mesh.jump(source, departure, output_local, landing_node, 0, true);
    const auto jump = mesh.jump(departure, approach, landing_node, landing_node, 0,
                                false, first_joint);
    for (int joint = first_joint + 1; joint < first_joint + bridge_count; ++joint)
    {
        mesh.arc(departure, CB_NODE_DST, landing_node, CB_NODE_JOINT, joint);
        mesh.arc(departure, CB_NODE_JOINT, joint, CB_NODE_SRC, jump.jump);
    }

    mesh.arc(approach, CB_NODE_DST, landing_node, CB_NODE_LOCAL, 90);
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
// Called by case322() for both bridge counts.
// Each alternate JOINT needs its own pair of directed arcs to the shared SRC.

void checkReturningGrounding()
{
    using namespace fpga;
    Mesh mesh(18, 12);
    constexpr Coord source{1, 4}, departure{4, 4}, approach{9, 4}, sink{10, 4};
    constexpr int first_joint = 40, second_joint = 41, return_dst = 74;
    auto task = connection(mesh, source, sink);
    const auto takeoff = mesh.jump(source, departure, output_local, landing_node, 0, true);
    auto outward = mesh.jump(departure, approach, landing_node, landing_node, 0,
                             false, first_joint);
    mesh.arc(departure, CB_NODE_DST, landing_node, CB_NODE_JOINT, second_joint);
    mesh.arc(departure, CB_NODE_JOINT, second_joint, CB_NODE_SRC, outward.jump);
    outward.joint = second_joint;
    const auto back = mesh.jump(approach, departure, landing_node, return_dst, 0);
    const auto finish = mesh.jump(departure, sink, return_dst, landing_node, 0,
                                  false, first_joint);
    Route expected{mesh.pin(source, output_local, true), takeoff, outward, back, finish};
    mesh.ground(expected, sink, landing_node);
    mesh.finalize();

    Route route;
    require(fixedTrace(mesh, task, source, output_local, route),
            "Grounding failed after returning to the Forward departure Crossbar");
    const auto &leased = mesh.tile(departure).cb.joint_busy.nodes;
    require(leased.testBit(first_joint) && leased.testBit(second_joint),
            "the route did not use a different JOINT on each visit to the departure Crossbar");
    fpga::releaseRouteLeases(route);
    route.insert(route.begin(), expected.front());
    expectPath(route, expected);
    mesh.audit();
}
// Require a second JOINT chain when Grounding needs the first JOINT on a return hop.
// Called by case322() after checking a disconnected suffix that never returns.

} // namespace

void case322()
{
    const auto single_bridge = rejectedBridgeWork(1);
    require(single_bridge > 0 && rejectedBridgeWork(6) == single_bridge,
            "Grounding repeated after changing an internal bridge in an unvisited Crossbar");
    checkReturningGrounding();
}
// Skip equivalent Forward bridges while preserving a bridge that changes the Grounding result.
// Called by runRoutingEngineRegression() for 3.22_grounding_skips_equivalent_departure_bridges.

} // namespace routing_engines
