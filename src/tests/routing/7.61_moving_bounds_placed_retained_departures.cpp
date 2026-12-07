#include "Mesh.h"

namespace routing_engines
{

static void checkRetainedDepartureWork(bool use_joints)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(32, 10);
    constexpr Coord driver{1, 4}, branch{3, 4}, sibling{3, 3}, sink{27, 4};
    constexpr int lane_a = 90, lane_b = 91;
    auto task = connection(mesh, driver, sink);
    task.fanout = true;
    auto &sibling_cell = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*task.from, "O", sibling_cell, "I0", "request");
    const auto trunk_task = mesh.task(*task.net, *task.from, sibling_cell);
    const auto trunk = mesh.line({driver, branch, sibling});
    const auto expected = mesh.line({driver, branch, {3, 7}, {9, 7}, {15, 7}, {21, 7}, {25, 6}, sink});

    const auto first = mesh.jump(branch, {4, 4}, landing_node, lane_a, 0, false, use_joints ? 51 : -1);
    if (use_joints)
    {
        for (int joint : {52, 53, 54})
        {
            mesh.arc(branch, CB_NODE_DST, landing_node, CB_NODE_JOINT, joint);
            mesh.arc(branch, CB_NODE_JOINT, joint, CB_NODE_SRC, first.jump);
        }
        mesh.tile(branch).cb_type->dst_src[landing_node].nodes.clearBit(expected[2].jump);
        mesh.arc(branch, CB_NODE_DST, landing_node, CB_NODE_JOINT, 55);
        mesh.arc(branch, CB_NODE_JOINT, 55, CB_NODE_SRC, expected[2].jump);
    }
    for (int x = 4; x < 17; ++x)
        for (int arrival : {lane_a, lane_b})
        {
            mesh.jump({x, 4}, {x + 1, 4}, arrival, lane_a);
            mesh.jump({x, 4}, {x + 1, 4}, arrival, lane_b, 1);
        }
    mesh.finalize();
    mesh.store(trunk_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    const auto before = work(Engine::moving_destination);
    require(traceMovingConnection(router, task), "placed routing missed the later retained departure");
    require(work(Engine::moving_destination) - before <= full_search_states_per_hop + 40,
            "the first retained departure exhausted the work intended for later departures");
    require(task.from->coord == driver && task.to->coord == sink, "the placed trace moved an endpoint");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(trunk_task), trunk);
    mesh.audit();
}
// Compare physical departure work when one or several JOINT paths reach the first JUMP.
// Called by case761() with direct exits and with bridged exits.
// Each lane and JOINT contributes separate physical arcs to the fixture.

void case761()
{
    checkRetainedDepartureWork(false);
    checkRetainedDepartureWork(true);
}
// Verify that an ordinary placed Moving trace gives a later retained departure its own search work.
// Called by runRoutingEngineRegression() for 7.61_moving_bounds_placed_retained_departures.

} // namespace routing_engines
