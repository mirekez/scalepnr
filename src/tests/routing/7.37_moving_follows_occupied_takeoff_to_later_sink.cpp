#include "Mesh.h"

namespace routing_engines
{
namespace
{

void checkLaterSink(bool protected_takeoff)
{
    Mesh mesh;
    const Coord source{1, 4}, first{3, 4}, destination{6, 4}, old_sink{8, 6}, peer{2, 7};
    auto task = connection(mesh, source, old_sink);
    auto &sibling = mesh.cell(peer, "sibling", {{"I0", false}});
    mesh.net(*task.from, "O", sibling, "I0", "request");
    const auto trunk = mesh.task(*task.net, *task.from, sibling);
    const auto trunk_path = mesh.line({source, peer});
    const auto expected = mesh.line({source, first, destination});
    const auto victim = occupyJump(mesh, expected[1]);
    victim.task.net->route_protected = protected_takeoff;
    mesh.packable(destination);
    mesh.finalize();
    mesh.store(trunk, trunk_path);
    task.from->outline.fixed = true;
    task.fanout = true;

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    std::string reason;
    const bool complete = router.moveUnfinishedDestination(task, nullptr, &reason, false);
    require(task.from->coord == source && sibling.coord == peer,
            "Moving changed the placed driver or sibling sink");
    expectPath(mesh.route(trunk), trunk_path);
    if (protected_takeoff)
    {
        require(!complete && task.to->coord == old_sink && router.route_stats.preempt_success == 0,
                "the placement trace borrowed a protected Takeoff");
        expectPath(mesh.route(victim.task), victim.original);
    }
    else
    {
        require(complete, reason);
        require(task.to->coord == destination && router.routeTaskIsComplete(task),
                "Moving did not accept the sink one jump past Takeoff");
        require(router.route_stats.preempt_success == 1 && router.pending_route_todo.empty() &&
                    router.repair_restart_todo.empty(),
                "the legal Takeoff did not finish its blocking Repair");
        expectPath(mesh.route(task), expected);
        expectPath(mesh.route(victim.task), victim.bypass);
    }
    mesh.audit();
}
// Check a later sink arrival reached through an eligible or protected Takeoff.
// Called by case737().

} // namespace

void case737()
{
    checkLaterSink(false);
    checkLaterSink(true);
}
// Move a destination after a verified Takeoff with an intermediate landing.
// Called by runRoutingEngineRegression() for 7.37_moving_follows_occupied_takeoff_to_later_sink.

} // namespace routing_engines
