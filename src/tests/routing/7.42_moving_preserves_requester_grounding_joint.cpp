#include "Mesh.h"

namespace routing_engines
{

void case742()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver_at{0, 4}, anchor_at{2, 4}, sibling_at{2, 2};
    constexpr Coord relay_at{7, 4}, target_at{9, 4};
    constexpr int arrival = 41, joint = 63;
    auto &driver = mesh.cell(driver_at, "fanout_driver", {{"O", true}});
    auto &sibling = mesh.cell(sibling_at, "stable_sink", {{"I0", false}});
    auto &target = mesh.cell(target_at, "placed_sink", {{"I0", false}});
    driver.outline.fixed = target.outline.fixed = true;

    auto &net = mesh.net(driver, "O", sibling, "I0", "signal");
    mesh.net(driver, "O", target, "I0", "signal");
    const auto seed = mesh.task(net, driver, sibling);
    auto branch = mesh.task(net, driver, target);
    branch.fanout = true;
    const auto seed_route = mesh.line({driver_at, anchor_at, sibling_at});
    const auto incoming = mesh.jump(relay_at, target_at, landing_node, arrival, 2);
    Route terminal;
    mesh.ground(terminal, target_at, arrival, input_local, joint);
    const auto transit = occupyJump(mesh, incoming);
    mesh.finalize();
    mesh.store(seed, seed_route);

    auto &target_tile = mesh.tile(target_at);
    require(packedInputJointReservations(target_tile).testBit(joint) &&
                !packedInputJointReservations(target_tile, &target, "I0").testBit(joint),
            "the Grounding JOINT should be reserved by the requesting input");

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.fanout_preemption_enabled = router.route_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    pnr::RouteDesign::BlockingRouteRepair repair(router, branch, true);
    const auto cut = RouteCutNode{relay_at, CB_NODE_SRC, incoming.jump};
    const pnr::GroundingTerminalPath path{arrival, joint, -1};
    const auto can_release_arrival = [&]
    {
        const auto reserved = packedInputJointReservations(target_tile, &target, "I0");
        std::vector<RouteCutNode> releases;
        return router.preemptGroundingTerminal(target_tile, input_local,
            pnr::incomingDstMaskForRouteTile(target_tile), reserved, branch, path,
            &releases, true, terminal, &cut).dst == arrival;
    };
    // Check the eligibility of the exact occupied Grounding arrival.
    // Called by case742() before and after the retained-branch proof.
    require(can_release_arrival(), "the transit owner should allow the paired Grounding cut");
    require(!pnr::route_detail::traceMovingConnection(router, branch, true),
            "the disconnected retained branch unexpectedly reached the sink");
    require(!target_tile.cb.joint_dst_deadend.nodes.testBit(joint) && can_release_arrival(),
            "the failed retained branch permanently hid the requesting input's Grounding");
    repair.finish(false);
    expectPath(mesh.route(seed), seed_route);
    expectPath(mesh.route(transit.task), transit.original);
    mesh.audit();
}
// Preserve a requesting input's JOINT during a failed retained Grounding proof.
// Called by runRoutingEngineRegression() for 7.42_moving_preserves_requester_grounding_joint.

} // namespace routing_engines
