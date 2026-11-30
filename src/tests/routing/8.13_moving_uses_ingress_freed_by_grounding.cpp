#include "Mesh.h"

namespace routing_engines
{
namespace
{

void checkGroundingIngress(bool protected_owner)
{
    Mesh mesh;
    const Coord driver{1, 4}, relay{5, 4}, sink{7, 4};
    const Coord other_driver{7, 5}, other_sink{9, 4};
    auto task = connection(mesh, driver, sink);
    task.from->outline.fixed = task.to->outline.fixed = true;
    const auto proposed = mesh.line({driver, relay, sink});
    const auto &ingress = proposed[2];
    const auto victim = occupyJump(mesh, ingress);
    victim.task.net->route_protected = protected_owner;
    auto &other_from = mesh.cell(other_driver, "unrelated_driver", {{"O", true}});
    auto &other_to = mesh.cell(other_sink, "unrelated_sink", {{"I0", false}});
    auto &other_net = mesh.net(other_from, "O", other_to, "I0", "unrelated");
    const auto unrelated_task = mesh.task(other_net, other_from, other_to);
    constexpr int other_arrival = 78;
    Route unrelated{mesh.pin(other_driver, output_local, true),
                    mesh.jump(other_driver, sink, output_local, other_arrival, 0, true),
                    mesh.jump(sink, other_sink, other_arrival, landing_node)};
    mesh.ground(unrelated, other_sink, landing_node);
    mesh.finalize();
    mesh.store(unrelated_task, unrelated);

    require(mesh.tile(relay).cb.src_busy.nodes.testBit(ingress.jump) &&
                mesh.tile(sink).cb.dst_busy.nodes.testBit(ingress.dst),
            "the same transit jump must own the SRC and the Grounding DST");
    require(unrelated[2].jump == ingress.jump,
            "the sink Crossbar must also have an unrelated lease for this SRC number");

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    std::string reason;
    const bool complete = router.moveUnfinishedTrunk(task, nullptr, &reason);
    if (protected_owner)
    {
        require(!complete && router.route_stats.preempt_success == 0,
                "the Grounding retry cut a protected owner");
        expectPath(mesh.route(victim.task), victim.original);
        mesh.audit();
        return;
    }

    require(complete, reason);
    require(task.from->coord == driver && task.to->coord == sink,
            "the occupied Grounding should keep both placements");
    expectPath(mesh.route(task), proposed);
    require(router.routeTaskIsComplete(victim.task), "Repair did not finish the displaced transit path");
    expectPath(mesh.route(victim.task), victim.bypass);
    require(router.route_stats.preempt_success == 1 && router.pending_route_todo.empty() &&
                router.repair_restart_todo.empty(),
            "Grounding left unhandled work or made an extra cut");
    expectPath(mesh.route(unrelated_task), unrelated);
    mesh.audit();
}
// Check the same occupied ingress with an eligible or protected transit owner.
// Called by case813().

} // namespace

void case813()
{
    checkGroundingIngress(true);
    checkGroundingIngress(false);
}
// Trace through the incoming SRC that the selected Grounding also releases.
// Called by runRoutingEngineRegression() for 8.13_moving_uses_ingress_freed_by_grounding.

} // namespace routing_engines
