#include "ReplacementWork.h"

namespace routing_engines
{

void case7117()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(16, 10);
    constexpr Coord source{3, 3}, retained{7, 3}, driver{12, 4}, owner_sink{12, 8};
    constexpr Coord old_sink{15, 4}, contested{13, 4}, reachable{12, 6};
    auto request = connection(mesh, driver, old_sink);
    request.fanout = true;
    request.from->outline.fixed = true;
    mesh.packable(contested);
    mesh.packable(reachable);
    mesh.line({driver, contested});
    const auto expected = mesh.line({driver, reachable});
    const auto alternate = occupyJump(mesh, expected[1]);

    auto owner = connection(mesh, source, owner_sink);
    Route original{mesh.pin(source, output_local, true),
                   mesh.jump(source, retained, output_local, anchor_node, 0, true),
                   mesh.jump(retained, driver, anchor_node, 70),
                   mesh.jump(driver, contested, 70),
                   mesh.jump(contested, owner_sink, anchor_node)};
    mesh.ground(original, owner_sink, anchor_node);
    addReplacementWork(mesh, driver, 70, {10, 8});
    for (int lane = 0; lane < 8; ++lane)
    {
        mesh.jump(retained, {11, 5}, anchor_node, 80 + lane, lane);
        // The reverse isolation check must run out of work before it can prove
        // that this sink has no connection to either retained origin.
        mesh.arc(owner_sink, CB_NODE_DST, 100 + lane, CB_NODE_LOCAL, input_local);
        for (int x = 8; x < owner_sink.x; ++x)
            mesh.jump({x, 8}, owner_sink, 80 + lane, 100 + lane, lane);
    }
    mesh.finalize();
    mesh.store(owner, original);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = router.fanout_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    std::string reason;
    const auto before = work(Engine::preemption_replacement);
    require(active.finish(router.routeWithSinkMoving(request, nullptr, &reason, false)), reason);
    const auto expanded = work(Engine::preemption_replacement) - before;
    require(expanded >= moving_trace_budget && expanded <= moving_trace_budget + 100,
            "direct Takeoff used " + std::to_string(expanded) + " replacement states");
    expectPath(mesh.route(owner), original);
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(alternate.task), alternate.bypass);
    mesh.audit();
}
// Check that one direct occupied JUMP leaves work for a second, replaceable owner.
// Called by runRoutingEngineRegression() for 7.117_moving_bounds_direct_takeoff_replacements.
// Each lane needs separate JUMPs from the retained origin and from the disconnected sink predecessors.

} // namespace routing_engines
