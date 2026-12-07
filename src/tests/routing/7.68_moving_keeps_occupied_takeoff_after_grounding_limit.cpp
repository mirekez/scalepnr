#include "Mesh.h"
#include "RouteMoving.h"

namespace routing_engines
{

void case768()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(24, 12);
    constexpr Coord driver{7, 4}, approach{16, 4}, relay{17, 7}, sink{20, 4};
    constexpr Coord incumbent_driver{4, 7}, incumbent_sink{15, 9};
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &owner_from = mesh.cell(incumbent_driver, "owner_driver", {{"O", true}});
    auto &owner_to = mesh.cell(incumbent_sink, "owner_sink", {{"I0", false}});
    auto &owner_net = mesh.net(owner_from, "O", owner_to, "I0", "transit");
    const auto owner = mesh.task(owner_net, owner_from, owner_to);
    const auto takeoff = mesh.jump(driver, relay, output_local, 94, 0, true);
    Route occupied{mesh.pin(incumbent_driver, output_local, true),
                   mesh.jump(incumbent_driver, driver, output_local, 70, 7, true),
                   mesh.jump(driver, relay, 70, takeoff.dst),
                   mesh.jump(relay, incumbent_sink, takeoff.dst, 93, 7)};
    mesh.ground(occupied, incumbent_sink, 93);
    Route bypass{occupied[0], occupied[1], mesh.jump(driver, incumbent_sink, 70, 93, 8)};
    mesh.ground(bypass, incumbent_sink, 93);
    Route expected{mesh.pin(driver, output_local, true), takeoff,
                   mesh.jump(relay, sink, takeoff.dst, 95)};
    mesh.ground(expected, sink, 95);

    for (int lane = 0; lane < 6; ++lane)
    {
        mesh.jump(driver, approach, output_local, 80 + lane, lane, true);
        mesh.jump(approach, {18, 4}, 80 + lane, 97);
    }
    mesh.jump({18, 2}, sink, 190, 90, 6, true);
    mesh.arc(sink, CB_NODE_DST, 90, CB_NODE_JOINT, 220);
    mesh.arc(sink, CB_NODE_JOINT, 220, CB_NODE_JOINT, 230);
    for (int joint = 240; joint < 1000; ++joint)
    {
        mesh.arc(sink, CB_NODE_JOINT, 230, CB_NODE_JOINT, joint);
        mesh.arc(sink, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);
    }
    mesh.finalize();
    mesh.store(owner, occupied);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    const auto routed = traceMovingConnection(router, request);
    require(active.finish(routed), "free Grounding exhausted the allowance and skipped the occupied Takeoff");
    require(router.route_stats.preempt_success == 1 && router.pending_route_todo.empty(),
            "the occupied Takeoff's owner was not reconnected inside the request");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(owner), bypass);
    mesh.audit();
}
// Preserve a usable occupied driver exit after the free Grounding probes spend their allowance.
// Called by runRoutingEngineRegression() for 7.68_moving_keeps_occupied_takeoff_after_grounding_limit.

} // namespace routing_engines
