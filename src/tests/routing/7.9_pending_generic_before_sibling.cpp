#include "Mesh.h"
#include "RouteTaskTiming.h"

namespace routing_engines
{

// Restore a queued Generic trunk before relocating a sibling that lost its Takeoff.
// Called by case79() for both queues used by Moving destinations.
static void restoreMovingSeed(bool deferred)
{
    Mesh mesh;
    const Coord source{2, 4}, sink{7, 4}, disconnected{9, 8};
    auto trunk = connection(mesh, source, sink);
    auto &peer = mesh.cell(disconnected, "waiting_sibling", {{"I0", false}}, true);
    peer.outline.fixed = true;
    mesh.net(*trunk.from, "O", peer, "I0", "request");
    auto sibling = mesh.task(*trunk.net, *trunk.from, peer);
    sibling.fanout = true;
    sibling.attempt = 1;
    const auto original = mesh.line({source, {4, 4}, sink});
    mesh.store(trunk, original);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.unrouteFailedRepair(*trunk.net, trunk.from, trunk.from_port);
    require(router.pending_route_todo.size() == 1 &&
                !router.sourceTreeHasCompleteExit(*trunk.from, trunk.from_port) &&
                !router.movingSourceNeedsRelocation(trunk),
            "fixture must have an empty tree with a free Takeoff");
    auto &queue = deferred ? router.moving_deferred_todo : router.route_todo;
    queue.swap(router.pending_route_todo);
    if (deferred)
        queue.push_back(sibling);
    else
        queue.insert(queue.begin(), sibling);

    pnr::MovingStageState<Task> moving;
    std::array<pnr::route_detail::RouteStageReport, 6> reports{};
    int low_progress = 0;
    router.performMovingRelocation(moving, low_progress, reports, [](const char *) {});
    require(router.route_todo.size() == 2 && router.moving_deferred_todo.empty() &&
                !router.route_stage_failed,
            "Moving must dispatch the queued trunk and account for the waiting sibling");
    const auto result = router.routeTaskBatch(pnr::RouteDesign::RouteTaskMode::Moving,
                                              router.route_todo, 1, 80);
    require(result.completed == 1 && router.routeTaskIsComplete(trunk) &&
                !router.routeTaskIsComplete(sibling),
            "the first Moving attempt must restore the trunk");
    require(result.deferred_fanout == 1 && router.pending_route_todo.size() == 1 &&
                router.pending_route_todo.front().to == &peer &&
                router.pending_route_todo.front().fanout,
            "the waiting sibling lost its queued attempt");
    require(trunk.from->coord == source && trunk.to->coord == sink &&
                peer.coord == disconnected,
            "restoring a free Takeoff moved an endpoint");
    expectPath(mesh.route(trunk), original);
    mesh.audit();
}

// Check Generic priority in the active and the post-focus deferred queues.
// Called by runRoutingEngineRegression() for 7.9_pending_generic_before_sibling.
void case79()
{
    restoreMovingSeed(false);
    restoreMovingSeed(true);
}

} // namespace routing_engines
