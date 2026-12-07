#include "Mesh.h"

namespace routing_engines
{

void case314()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord cut{3, 3}, landing{4, 3}, request_sink{7, 3};
    constexpr Coord owner_at{3, 5}, owner_sink{8, 4}, decoy_at{4, 4}, bypass_at{4, 5};
    constexpr int owner_ingress = 71, owner_terminal = 72;
    constexpr int decoy_ingress = 73, bypass_ingress = 74, bypass_joint = 80;
    constexpr int layers = 6, lane_count = 6, first_joint = 40;
    auto requester = connection(mesh, cut, request_sink);
    const auto request = mesh.line({cut, landing, request_sink});
    auto &driver = mesh.cell(owner_at, "owned_driver", {{"O", true}});
    auto &load = mesh.cell(owner_sink, "owned_sink", {{"I0", false}});
    auto &net = mesh.net(driver, "O", load, "I0", "occupied_exit");
    auto victim = mesh.task(net, driver, load);
    Route original{mesh.pin(owner_at, output_local, true),
                   mesh.jump(owner_at, cut, output_local, owner_ingress, 1, true),
                   mesh.jump(cut, landing, owner_ingress),
                   mesh.jump(landing, owner_sink, landing_node, owner_terminal)};
    mesh.ground(original, owner_sink, owner_terminal);

    const auto decoy = mesh.jump(cut, decoy_at, owner_ingress, decoy_ingress, 1);
    mesh.tile(cut).cb_type->dst_src[owner_ingress].nodes.clearBit(decoy.jump);
    mesh.arc(decoy_at, CB_NODE_DST, decoy_ingress, CB_NODE_JOINT, 199);
    for (int lane = 0; lane < lane_count; ++lane)
    {
        mesh.arc(cut, CB_NODE_DST, owner_ingress, CB_NODE_JOINT, first_joint + lane);
        for (int layer = 1; layer < layers; ++layer)
            for (int previous = 0; previous < lane_count; ++previous)
                mesh.arc(cut, CB_NODE_JOINT, first_joint + (layer - 1) * lane_count + previous,
                         CB_NODE_JOINT, first_joint + layer * lane_count + lane);
        mesh.arc(cut, CB_NODE_JOINT, first_joint + (layers - 1) * lane_count + lane,
                 CB_NODE_SRC, decoy.jump);
    }

    Route bypass{original[0], original[1],
                 mesh.jump(cut, bypass_at, owner_ingress, bypass_ingress, 0, false, bypass_joint),
                 mesh.jump(bypass_at, owner_sink, bypass_ingress, owner_terminal, 2)};
    mesh.ground(bypass, owner_sink, owner_terminal);
    mesh.store(victim, original);
    mesh.finalize();
    mesh.router.route_preemption_enabled = true;

    require(mesh.router.routeNetTask(requester),
            "equivalent JOINT chains exhausted the replacement proof before the valid departure");
    expectPath(mesh.route(requester), request);
    expectPath(mesh.route(victim), bypass);
    require(mesh.router.route_stats.preempt_success == 1, "the requester did not use the proved cut");
    mesh.audit();
}
// Check that an occupied Takeoff can be replaced past a dense dead JOINT corridor.
// Called by runRoutingEngineRegression() for 3.14_replacement_skips_equivalent_joint_chains.

} // namespace routing_engines
