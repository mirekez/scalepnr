#include "Mesh.h"

#include <format>

namespace routing_engines
{

void case767()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(34, 16);
    constexpr Coord source{28, 6}, old_sink{12, 8}, new_sink{28, 8};
    constexpr Coord first_landing{17, 7}, false_approach{15, 7};
    constexpr int false_dst = 97;
    auto task = connection(mesh, source, old_sink);
    task.from->outline.fixed = true;
    mesh.packable(new_sink);
    const auto replacement = mesh.line({source, new_sink});

    for (int lane = 0; lane < 7; ++lane)
    {
        const auto takeoff = mesh.jump(source, first_landing, output_local, 80 + lane, lane, true);
        mesh.jump(first_landing, false_approach, takeoff.dst, false_dst);
    }
    mesh.arc(false_approach, CB_NODE_DST, false_dst, CB_NODE_LOCAL, 190);

    constexpr Coord unrelated_source{15, 8};
    constexpr int unrelated_dst = 190, entrance_joint = 220, relay_joint = 230;
    mesh.jump(unrelated_source, old_sink, output_local, unrelated_dst, 0, true);
    mesh.arc(old_sink, CB_NODE_DST, unrelated_dst, CB_NODE_JOINT, entrance_joint);
    mesh.arc(old_sink, CB_NODE_JOINT, entrance_joint, CB_NODE_JOINT, relay_joint);
    for (int joint = 240; joint < 1000; ++joint)
    {
        mesh.arc(old_sink, CB_NODE_JOINT, relay_joint, CB_NODE_JOINT, joint);
        mesh.arc(old_sink, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);
    }
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest active(router, task, true);
    const auto before = work(Engine::backward_join);
    require(!traceMovingConnection(router, task, false, MovingForwardProbe::before_endpoint_relocation),
            "Grounding connected the placed sink to the unrelated Takeoff");
    require(task.from->coord == source && task.to->coord == old_sink,
            "the placed probe moved an endpoint");
    const auto expanded = work(Engine::backward_join) - before;
    require(expanded > 0 && expanded <= initial_moving_placement_states,
            std::format("the remote placed sink used {} Grounding states", expanded));

    router.moving_trunks_stage = false;
    std::string reason;
    require(active.finish(router.routeWithSinkMoving(task, nullptr, &reason, false)), reason);
    require(task.from->coord == source && task.to->coord == new_sink && router.routeTaskIsComplete(task),
            "Moving destinations did not connect the alternate sink");
    expectPath(mesh.route(task), replacement);
    mesh.audit();
}
// Bound Grounding at the remote placed sink and finish the connection using a nearby placement.
// Called by runRoutingEngineRegression() for 7.67_moving_bounds_grounding_before_remote_sink_move.

} // namespace routing_engines
