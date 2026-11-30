#include "Mesh.h"

namespace routing_engines
{

void case730()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{3, 4}, target{4, 4}, relay{5, 4};
    constexpr int direct_dst = 60, relay_dst = 61, detour_dst = 62;
    constexpr int first_joint = 42, middle_joint = 43, last_joint = 44;
    auto task = connection(mesh, source, target);
    task.from->outline.fixed = task.to->outline.fixed = true;

    const auto direct = mesh.jump(source, target, output_local, direct_dst, 0, true);
    const auto direct_owner = occupyJump(mesh, direct);
    mesh.arc(target, CB_NODE_DST, direct_dst, CB_NODE_JOINT, first_joint);
    mesh.arc(target, CB_NODE_JOINT, first_joint, CB_NODE_JOINT, middle_joint);
    mesh.arc(target, CB_NODE_JOINT, middle_joint, CB_NODE_JOINT, last_joint);
    mesh.arc(target, CB_NODE_JOINT, last_joint, CB_NODE_LOCAL, input_local);

    Route detour{mesh.pin(source, output_local, true),
                 mesh.jump(source, relay, output_local, relay_dst, 0, true),
                 mesh.jump(relay, target, relay_dst, detour_dst, 1)};
    mesh.ground(detour, target, detour_dst);

    const Coord foreign_start{9, 8}, foreign_approach{7, 6}, foreign_end{9, 4};
    auto &foreign_driver = mesh.cell(foreign_start, "detour_driver", {{"O", true}});
    auto &foreign_sink = mesh.cell(foreign_end, "detour_sink", {{"I0", false}});
    auto &foreign_net = mesh.net(foreign_driver, "O", foreign_sink, "I0", "detour");
    const auto foreign_task = mesh.task(foreign_net, foreign_driver, foreign_sink);
    Route foreign{mesh.pin(foreign_start, output_local, true),
                  mesh.jump(foreign_start, foreign_approach, output_local, 70, 7, true),
                  mesh.jump(foreign_approach, source, 70, 74, 7),
                  mesh.jump(source, relay, 74, relay_dst),
                  mesh.jump(relay, foreign_end, relay_dst, 72, 7)};
    mesh.ground(foreign, foreign_end, 72);
    mesh.jump(foreign_approach, foreign_end, 70, 72, 8);
    mesh.finalize();
    mesh.store(foreign_task, foreign);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    pnr::RouteDesign::BlockingRouteRepair repair(router, task, true);
    const bool complete = pnr::route_detail::traceMovingConnection(router, task, true);
    require(repair.finish(complete), "the occupied direct jump can reach typed Grounding");
    expectPath(mesh.route(task), {mesh.pin(source, output_local, true), direct,
                                 mesh.pin(target, input_local, false)});
    expectPath(mesh.route(foreign_task), foreign);
    require(router.routeTaskIsComplete(direct_owner.task),
            "the short Takeoff victim did not finish Repair");
    expectPath(mesh.route(direct_owner.task), direct_owner.bypass);
    mesh.audit();
}
// Ground a placed Generic connection through an occupied direct jump before a remote detour.
// Called by runRoutingEngineRegression() for 7.30_moving_grounds_occupied_takeoff_before_detour.

} // namespace routing_engines
