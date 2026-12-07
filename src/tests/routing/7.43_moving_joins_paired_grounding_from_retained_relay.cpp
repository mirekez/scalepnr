#include "Mesh.h"

namespace routing_engines
{
namespace
{

void checkPairedGrounding(bool protected_owner)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{0, 4}, branch_point{2, 4}, sibling_at{2, 2};
    constexpr Coord relay{7, 4}, target_at{9, 4};
    constexpr int relay_dst = 37, target_dst = 41, joint = 63;
    auto &driver = mesh.cell(source, "fanout_driver", {{"O", true}});
    auto &sibling = mesh.cell(sibling_at, "stable_sink", {{"I0", false}});
    auto &target = mesh.cell(target_at, "placed_sink", {{"I0", false}});
    driver.outline.fixed = target.outline.fixed = true;

    auto &net = mesh.net(driver, "O", sibling, "I0", "signal");
    mesh.net(driver, "O", target, "I0", "signal");
    const auto seed = mesh.task(net, driver, sibling);
    auto branch = mesh.task(net, driver, target);
    branch.fanout = true;
    const auto seed_route = mesh.line({source, branch_point, sibling_at});
    const auto first_jump = mesh.jump(branch_point, relay, landing_node, relay_dst, 2);
    const auto final_jump = mesh.jump(relay, target_at, relay_dst, target_dst, 2);
    Route expected{seed_route[0], seed_route[1], first_jump, final_jump};
    mesh.ground(expected, target_at, target_dst, input_local, joint);
    const auto transit = occupyJump(mesh, final_jump);
    transit.task.net->route_protected = protected_owner;
    mesh.finalize();
    mesh.store(seed, seed_route);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.fanout_preemption_enabled = router.route_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest repair(router, branch, true);
    const auto before = work(Engine::backward_join);
    const bool completed = pnr::route_detail::traceMovingConnection(router, branch, true);
    require(work(Engine::backward_join) - before < 512, "the two-jump proof exhausted its allowance");
    require(completed == !protected_owner, "the paired Grounding used the wrong owner policy");
    require(repair.finish(completed) == completed, "Repair could not finish the displaced transit");
    expectPath(mesh.route(seed), seed_route);
    if (protected_owner)
    {
        const auto binding = net.findRouteBinding(
            branch.from, branch.to, branch.from_port, branch.to_port, branch.net_name);
        require(binding.index >= net.routes.size(), "the protected owner was displaced");
    }
    else
        expectPath(mesh.route(branch), expected);
    expectPath(mesh.route(transit.task), protected_owner ? transit.original : transit.bypass);
    require(router.route_stats.preempt_success == (protected_owner ? 0 : 1),
            "the paired Grounding should cut only the eligible transit");
    mesh.audit();
}
// Prove a two-jump retained approach and check the last jump's owner policy.
// Called by case743() with an eligible transit and with a protected owner.

void checkReservedGroundingAfterFreeTrace()
{
    using namespace fpga;
    Mesh mesh(10, 10);
    constexpr Coord source{0, 4}, far_branch{4, 1}, near_branch{9, 2}, sibling_at{9, 3};
    constexpr Coord sink{9, 4}, corridor_end{9, 5};
    constexpr int first_arrival = 100, lanes = 12, free_terminal = 70, occupied_terminal = 71;
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sibling = mesh.cell(sibling_at, "stable_sink", {{"I0", false}});
    auto &load = mesh.cell(sink, "held_sink", {{"I0", false}});
    auto &net = mesh.net(driver, "O", sibling, "I0", "signal");
    mesh.net(driver, "O", load, "I0", "signal");
    const auto seed = mesh.task(net, driver, sibling);
    auto branch = mesh.task(net, driver, load);
    branch.fanout = true;
    const auto trunk = mesh.line({source, far_branch, {5, 1}, {6, 1},
                                 {7, 1}, {8, 1}, {9, 1}, near_branch, sibling_at});

    const auto final_jump = mesh.jump(near_branch, sink, landing_node, occupied_terminal, 2);
    Route expected(trunk.begin(), trunk.end() - 3);
    expected.push_back(final_jump);
    mesh.ground(expected, sink, occupied_terminal);
    const auto transit = occupyJump(mesh, final_jump);
    mesh.jump(corridor_end, sink, first_arrival, free_terminal, 3);
    mesh.arc(sink, CB_NODE_DST, free_terminal, CB_NODE_LOCAL, input_local);
    for (int x = 3; x < corridor_end.x; ++x)
        for (int lane = 0; lane < lanes; ++lane)
        {
            const auto edge = mesh.jump({x, 5}, {x + 1, 5},
                                        first_arrival + lane, first_arrival + lane, lane);
            for (int entry = 0; entry < lanes; ++entry)
                mesh.arc({x, 5}, CB_NODE_DST, first_arrival + entry, CB_NODE_SRC, edge.jump);
        }
    mesh.finalize();
    mesh.store(seed, trunk);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_preemption_enabled = router.fanout_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest request(router, branch, true);
    const auto before = work(Engine::backward_join);
    const bool completed = pnr::route_detail::traceMovingConnection(router, branch, true,
        pnr::route_detail::MovingForwardProbe::protected_endpoint);
    const auto expanded = work(Engine::backward_join) - before;
    require(completed, "the free trace hid the reserved Grounding proof after " +
                       std::to_string(expanded) + " backward states");
    require(expanded > 9500 && expanded <= 10000,
            "the occupied proof should spend part of the 500 states left after free Grounding");
    require(request.finish(completed), "the occupied last JUMP did not keep its owner connected");
    expectPath(mesh.route(branch), expected);
    expectPath(mesh.route(seed), trunk);
    expectPath(mesh.route(transit.task), transit.bypass);
    mesh.audit();
}
// Use the reserved occupied Grounding work after the free approach exhausts its share.
// Called by case743() with a held sink and a retained source tree.
// The disconnected corridor needs distinct physical lanes across several Tiles.

} // namespace

void case743()
{
    checkPairedGrounding(false);
    checkPairedGrounding(true);
    checkReservedGroundingAfterFreeTrace();
}
// Exercise both outcomes of the occupied retained Grounding proof.
// Called by runRoutingEngineRegression() for 7.43_moving_joins_paired_grounding_from_retained_relay.

} // namespace routing_engines
