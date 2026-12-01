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
    pnr::RouteDesign::BlockingRouteRepair repair(router, branch, true);
    const auto before = work(Engine::docking_backward);
    const bool completed = pnr::route_detail::traceMovingConnection(router, branch, true);
    require(work(Engine::docking_backward) - before < 512, "the two-jump proof exhausted its allowance");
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
    require(router.route_stats.preempt_success == (protected_owner ? 0 : 1) &&
                router.repair_restart_todo.empty(),
            "the paired Grounding should cut only the eligible transit");
    mesh.audit();
}
// Prove a two-jump retained approach and check the last jump's owner policy.
// Called by case743() with an eligible transit and with a protected owner.

} // namespace

void case743()
{
    checkPairedGrounding(false);
    checkPairedGrounding(true);
}
// Exercise both outcomes of the occupied retained Grounding proof.
// Called by runRoutingEngineRegression() for 7.43_moving_joins_paired_grounding_from_retained_relay.

} // namespace routing_engines
