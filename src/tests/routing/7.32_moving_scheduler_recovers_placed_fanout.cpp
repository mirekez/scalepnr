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

static void recoversDemotedTrunkInActiveBatch()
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
    require(!batch.failed && batch.attempted == 1 && batch.completed == 1 &&
                router.route_todo.front().remove_after_pass && router.routeTaskIsComplete(task),
            "Fanout batch returned before completing its missing trunk");
    require(router.fanout_stage && !router.moving_stage &&
                router.route_progress_stage == pnr::route_detail::FANOUT_STAGE_INDEX &&
                router.pending_route_todo.empty() && router.moving_deferred_todo.empty() &&
                router.moving_destination_todo.empty(),
            "trunk fallback left active flags or queued connections after returning");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Complete a demoted trunk inside the Fanout batch and restore its dispatch context.
// Called by case732().

void case732()
{
    recoversPlacedFanout();
    recoversDemotedTrunkInActiveBatch();
}
// Check placed Fanout recovery and inline Moving for a missing trunk.
// Called by runRoutingEngineRegression() for 7.32_moving_scheduler_recovers_placed_fanout.

} // namespace routing_engines
