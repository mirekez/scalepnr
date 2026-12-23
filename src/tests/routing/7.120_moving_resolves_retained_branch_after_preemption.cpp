#include "Mesh.h"
#include "MovingRollback.h"

namespace routing_engines
{
void case7120()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord source{0, 4}, retained{4, 4}, sibling_at{7, 3}, target_at{6, 4};
    constexpr Coord moved_driver_at{5, 2};
    constexpr int target_dst = 42, victim_sink_dst = 65, replacement_dst = 66;
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sibling = mesh.cell(sibling_at, "sibling", {{"I0", false}, {"I1", false}});
    auto &target = mesh.cell(target_at, "requester", {{"I0", false}});
    auto &victim_driver = mesh.cell(retained, "movable_driver", {{"O", true}}, true);
    driver.outline.fixed = sibling.outline.fixed = target.outline.fixed = true;
    mesh.packable(moved_driver_at);

    auto &net = mesh.net(driver, "O", sibling, "I0", "retained_signal");
    mesh.net(driver, "O", target, "I0", "retained_signal");
    auto seed = mesh.task(net, driver, sibling);
    auto branch = mesh.task(net, driver, target);
    branch.fanout = true;
    auto victim = mesh.task(mesh.net(victim_driver, "O", sibling, "I1", "victim"),
                            victim_driver, sibling, "I1");

    const auto retained_path = mesh.line({source, retained, sibling_at});
    const auto blocked_jump = mesh.jump(retained, target_at, anchor_node, target_dst, 2);
    Route request_path{retained_path[0], retained_path[1], blocked_jump};
    mesh.ground(request_path, target_at, target_dst);
    auto shared_takeoff = blocked_jump;
    shared_takeoff.local = output_local;
    shared_takeoff.pos = 0;
    mesh.arc(retained, CB_NODE_LOCAL, output_local, CB_NODE_SRC, blocked_jump.jump);
    Route victim_path{mesh.pin(retained, output_local, true), shared_takeoff,
        mesh.jump(target_at, sibling_at, target_dst, victim_sink_dst, 2)};
    mesh.ground(victim_path, sibling_at, victim_sink_dst, secondary_local);
    Route replacement{mesh.pin(moved_driver_at, output_local, true),
        mesh.jump(moved_driver_at, sibling_at, output_local, replacement_dst, 3, true)};
    mesh.ground(replacement, sibling_at, replacement_dst, secondary_local);
    mesh.finalize();
    mesh.store(seed, retained_path);
    mesh.store(victim, victim_path);
    // The retained branch and the competing route end on different inputs of one cell.
    sibling.wires.shrink_to_fit();
    const size_t original_capacity = sibling.wires.capacity();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_preemption_enabled = router.fanout_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(&target);
    pnr::RouteDesign::ActiveRouteRequest request(router, branch, true);
    pnr::MovingRollback movement(&request.cuts);
    require(traceMovingConnection(router, branch, true, MovingForwardProbe::protected_endpoint),
            "could not join the occupied Landing by moving the other driver");
    require(request.finish(true), "the paired Landing must finish both routes");
    require(victim_driver.coord == moved_driver_at, "the occupied owner must move its driver");
    require(sibling.wires.capacity() > original_capacity, "the child did not grow the shared route storage");
    require(!mesh.route(branch).empty() && mesh.route(branch).front().type == Wire::WIRE_FORK,
            "the new branch lost its retained fork");
    expectPath(mesh.route(branch), request_path);
    expectPath(mesh.route(seed), retained_path);
    expectPath(mesh.route(victim), replacement);
    mesh.audit();
}
// Verify a Fanout fork survives its sibling's storage growth during a child driver move.
// Called by runRoutingEngineRegression() for 7.120_moving_resolves_retained_branch_after_preemption.

} // namespace routing_engines
