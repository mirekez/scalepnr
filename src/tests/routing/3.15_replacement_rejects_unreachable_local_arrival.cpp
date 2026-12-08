#include "Mesh.h"

namespace routing_engines
{

static void rejectUnreachableReplacement(bool reserve_transit)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord requester_at{5, 4}, target{8, 4}, owner_at{8, 8}, outside{1, 4};
    constexpr Coord decoy_first{7, 4}, decoy_last{7, 5};
    constexpr int requester_ingress = 41, owner_ingress = 42, remote_ingress = 44;
    constexpr int shared_joint = 43, reserved_joint = 64, transit_joint = 70;
    constexpr int first_lane_dst = 80, lanes = 12;

    auto request = connection(mesh, requester_at, target);
    Route requested{mesh.pin(requester_at, output_local, true),
                    mesh.jump(requester_at, target, output_local, requester_ingress, 0, true)};
    mesh.ground(requested, target, requester_ingress, input_local, shared_joint);
    auto &driver = mesh.cell(owner_at, "retained_driver", {{"O", true}});
    auto &load = mesh.cell(target, "retained_input", {{"I1", false}});
    auto &net = mesh.net(driver, "O", load, "I1", "retained_signal");
    auto owner = mesh.task(net, driver, load, "I1");
    Route original{mesh.pin(owner_at, output_local, true),
                   mesh.jump(owner_at, target, output_local, owner_ingress, 0, true)};
    mesh.ground(original, target, owner_ingress, secondary_local, shared_joint);

    mesh.arc(target, CB_NODE_DST, owner_ingress, CB_NODE_JOINT, reserved_joint);
    mesh.arc(target, CB_NODE_JOINT, reserved_joint, CB_NODE_LOCAL, secondary_local);
    mesh.jump(target, outside, owner_ingress, remote_ingress, 2);
    mesh.jump(outside, target, remote_ingress, remote_ingress, 2);
    mesh.arc(target, CB_NODE_DST, remote_ingress, CB_NODE_LOCAL, secondary_local);

    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(target, decoy_first, owner_ingress, first_lane_dst + lane, lane);
        for (int arrival = 0; arrival < lanes; ++arrival)
            mesh.jump(decoy_first, decoy_last, first_lane_dst + arrival, first_lane_dst + lane, lane);
        if (reserve_transit)
            mesh.jump(decoy_last, target, first_lane_dst + lane, remote_ingress, 0, false, transit_joint);
        else
            mesh.arc(decoy_last, CB_NODE_DST, first_lane_dst + lane, CB_NODE_JOINT, transit_joint);
    }

    mesh.store(owner, original);
    mesh.finalize();
    auto &tile = mesh.tile(target);
    tile.input_joint_reservations_initialized = true;
    tile.input_joint_reservations.emplace_back(nullptr, NodeMask{0, 1} << reserved_joint);
    if (reserve_transit)
    {
        auto &transit = mesh.tile(decoy_last);
        transit.input_joint_reservations_initialized = true;
        transit.input_joint_reservations.emplace_back(nullptr, NodeMask{0, 1} << transit_joint);
    }
    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    const auto before = work(Engine::preemption_replacement);
    require(!router.routeWithDriverMoving(request, nullptr, nullptr, nullptr, nullptr,
                                          nullptr, nullptr, /*fixed_endpoints=*/true),
            "preemption accepted a replacement outside the corridor or through a reserved JOINT");
    const auto expanded = work(Engine::preemption_replacement) - before;
    require(expanded > 0 && expanded < 32,
            "the rejected replacement expanded " + std::to_string(expanded) + " states");
    expectPath(mesh.route(owner), original);
    mesh.audit();
}
// Reject replacements through a reserved JOINT at the sink or in the decoy corridor.
// Called by case315().

void case315()
{
    rejectUnreachableReplacement(false);
    rejectUnreachableReplacement(true);
}
// Verify that the reverse guide treats packed JOINTs as unavailable for transit.
// Called by runRoutingEngineRegression() for 3.15_replacement_rejects_unreachable_local_arrival.

} // namespace routing_engines
