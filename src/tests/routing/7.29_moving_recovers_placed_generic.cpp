#include "Mesh.h"

namespace routing_engines
{

void case729()
{
    Mesh mesh;
    const Coord source{1, 4}, anchor{3, 4}, relay{6, 4}, sink{8, 4};
    auto task = connection(mesh, source, sink);
    const auto expected = mesh.line({source, anchor, relay, sink});
    const auto victim = occupyJump(mesh, expected[1]);
    mesh.jump(source, {1, 6}, output_local, 46, 1, true);
    mesh.arc({1, 6}, fpga::CB_NODE_DST, 46, fpga::CB_NODE_JOINT, 47);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    require(!task.fanout && !router.movingSourceNeedsRelocation(task),
            "fixture must have a Generic task with a free but disconnected departure");
    require(router.routeTaskOrFail(task, "Moving destinations", true, true),
            "Moving lost the Generic Takeoff after exhausting destination placements");
    require(task.from->coord == source && task.to->coord == sink,
            "placed recovery relocated an endpoint");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(victim.task), victim.bypass);
    require(router.pending_route_todo.empty(),
            "the requester left its transit victim queued");
    mesh.audit();
}
// Finish a Generic connection through an occupied Takeoff after Destination Moving exhausts.
// Called by runRoutingEngineRegression() for 7.29_moving_recovers_placed_generic.

} // namespace routing_engines
