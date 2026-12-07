#include "Mesh.h"

namespace routing_engines
{

void case316()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord repeated{4, 4}, owner_source{4, 6}, original_landing{5, 5};
    constexpr Coord requester_sink{7, 6}, owner_sink{7, 4};
    constexpr Coord first_turn{4, 5}, second_turn{4, 3}, decoy{5, 4};
    constexpr Coord first_bypass{5, 3}, second_bypass{6, 3};
    constexpr int first_arrival = 70, second_arrival = 71, third_arrival = 72, fourth_arrival = 73, finish = 74;
    constexpr int layers = 6, lanes = 6, joint_base = 40;
    auto requester = connection(mesh, repeated, requester_sink);
    const auto request = mesh.line({repeated, original_landing, requester_sink});
    auto &driver = mesh.cell(owner_source, "owned_driver", {{"O", true}});
    auto &load = mesh.cell(owner_sink, "owned_sink", {{"I0", false}});
    auto &net = mesh.net(driver, "O", load, "I0", "owned_transit");
    auto victim = mesh.task(net, driver, load);
    Route original{mesh.pin(owner_source, output_local, true),
                   mesh.jump(owner_source, repeated, output_local, first_arrival, 0, true),
                   mesh.jump(repeated, original_landing, first_arrival),
                   mesh.jump(original_landing, owner_sink, landing_node, finish)};
    mesh.ground(original, owner_sink, finish);
    const Wire decoy_exit = mesh.jump(repeated, decoy, third_arrival);
    mesh.tile(repeated).cb_type->dst_src[third_arrival].nodes.clearBit(decoy_exit.jump);
    mesh.jump(decoy, repeated, landing_node, fourth_arrival);
    mesh.jump(repeated, owner_sink, fourth_arrival, finish, 1);
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.arc(repeated, CB_NODE_DST, third_arrival, CB_NODE_JOINT, joint_base + lane);
        for (int layer = 1; layer < layers; ++layer)
            for (int previous = 0; previous < lanes; ++previous)
                mesh.arc(repeated, CB_NODE_JOINT, joint_base + (layer - 1) * lanes + previous,
                         CB_NODE_JOINT, joint_base + layer * lanes + lane);
        mesh.arc(repeated, CB_NODE_JOINT, joint_base + (layers - 1) * lanes + lane,
                 CB_NODE_SRC, decoy_exit.jump);
    }
    Route bypass{original[0], original[1],
                 mesh.jump(repeated, first_turn, first_arrival),
                 mesh.jump(first_turn, repeated, landing_node, second_arrival),
                 mesh.jump(repeated, second_turn, second_arrival),
                 mesh.jump(second_turn, repeated, landing_node, third_arrival),
                 mesh.jump(repeated, first_bypass, third_arrival, landing_node, 0, false, 90),
                 mesh.jump(first_bypass, second_bypass, landing_node),
                 mesh.jump(second_bypass, owner_sink, landing_node, finish)};
    mesh.ground(bypass, owner_sink, finish);
    mesh.store(victim, original);
    mesh.finalize();
    mesh.router.route_preemption_enabled = true;
    const auto before = work(Engine::preemption_replacement);
    require(mesh.router.routeNetTask(requester), "ineligible fourth Tile visit hid the valid replacement");
    require(work(Engine::preemption_replacement) - before < 128,
            "replacement retried equivalent JOINT chains after the Tile visit limit");
    expectPath(mesh.route(requester), request);
    expectPath(mesh.route(victim), bypass);
    require(mesh.router.route_stats.preempt_success == 1, "requester did not use the proved cut");
    mesh.audit();
}
// Check that a refused fourth Tile visit cannot trigger equivalent JOINT-chain retries.
// Called by runRoutingEngineRegression() for 3.16_replacement_skips_refused_tile_reentry.

} // namespace routing_engines
