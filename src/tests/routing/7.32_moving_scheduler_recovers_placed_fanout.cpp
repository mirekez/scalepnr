#include "Mesh.h"
#include "RouteTaskTiming.h"

namespace routing_engines
{

static void recoversPlacedFanout()
{
    Mesh mesh;
    const Coord source{1, 4}, landing{3, 4}, relay{6, 4}, sink{8, 4}, peer{2, 7};
    auto task = connection(mesh, source, sink);
    const auto expected = mesh.line({source, landing, relay, sink});
    const auto victim = occupyJump(mesh, expected[1]);
    auto &sibling = mesh.cell(peer, "sibling", {{"I0", false}});
    mesh.net(*task.from, "O", sibling, "I0", "request");
    const auto trunk = mesh.task(*task.net, *task.from, sibling);
    const auto trunk_path = mesh.line({source, peer});
    mesh.finalize();
    mesh.store(trunk, trunk_path);
    task.fanout = true;
    task.attempt = 1;

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_todo.push_back(task);
    std::array<pnr::route_detail::RouteStageReport, 6> reports{};
    router.routeMovingConnections(reports);

    require(router.routeTaskIsComplete(task) && router.route_todo.empty(),
            "Moving scheduler failed before its placed Fanout recovery");
    require(task.from->coord == source && task.to->coord == sink && !router.moving_focus_inst,
            "placed recovery changed an endpoint or opened a new placement focus");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(trunk), trunk_path);
    expectPath(mesh.route(victim.task), victim.bypass);
    require(router.pending_route_todo.empty(),
            "the requester left its transit victim queued");
    mesh.audit();
}
// Recover a placed Fanout from the scheduler after destination relocation runs out of places.
// Called by case732().

static void handsOffDemotedTrunk()
{
    Mesh mesh;
    const Coord source{1, 4}, sink{8, 4};
    auto task = connection(mesh, source, sink);
    const auto expected = mesh.line({source, {4, 4}, sink});
    mesh.finalize();

    auto &router = mesh.router;
    router.fanout_stage = true;
    router.route_progress_stage = pnr::route_detail::FANOUT_STAGE_INDEX;
    router.route_todo.push_back(task);
    const auto batch = router.routeTaskBatch(pnr::RouteDesign::RouteTaskMode::Fanout,
                                             router.route_todo, 1, 5);
    require(!batch.failed && batch.attempted == 0 && batch.deferred_fanout == 1 &&
                router.route_todo.front().remove_after_pass && router.pending_route_todo.empty() &&
                router.moving_deferred_todo.empty() && router.moving_destination_todo.size() == 1 &&
                router.moving_destination_todo.front().net == task.net,
            "Fanouts left the demoted trunk in its current stage");

    router.fanout_stage = false;
    router.moving_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    router.route_todo = std::move(router.moving_destination_todo);
    std::array<pnr::route_detail::RouteStageReport, 6> reports{};
    require(router.routeMovingConnections(reports) && router.routeTaskIsComplete(task),
            "Moving destinations did not complete the handed-off trunk");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Check that a demoted trunk can go directly from Fanouts to Moving destinations.
// Called by case732().

void case732()
{
    recoversPlacedFanout();
    handsOffDemotedTrunk();
}
// Check a placed Fanout recovery and a direct handoff to Moving destinations.
// Called by runRoutingEngineRegression() for 7.32_moving_scheduler_recovers_placed_fanout.

} // namespace routing_engines
