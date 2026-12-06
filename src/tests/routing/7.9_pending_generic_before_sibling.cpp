#include "Mesh.h"
#include "RouteTaskTiming.h"

namespace routing_engines
{

// Restore a queued Generic trunk before relocating a sibling that lost its Takeoff.
// Called by case79() with the sibling before its trunk in Moving work.
static void restoreMovingSeed()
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
    Route branch{mesh.jump({4, 4}, {6, 6}, landing_node),
                 mesh.jump({6, 6}, disconnected, landing_node)};
    mesh.ground(branch, disconnected, landing_node);
    mesh.store(trunk, original);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.unrouteFailedRepair(*trunk.net, trunk.from, trunk.from_port);
    require(router.pending_route_todo.size() == 1 &&
                !router.sourceTreeHasCompleteExit(*trunk.from, trunk.from_port) &&
                !router.movingSourceNeedsRelocation(trunk),
            "fixture must have an empty tree with a free Takeoff");
    router.route_todo.swap(router.pending_route_todo);
    router.route_todo.insert(router.route_todo.begin(), sibling);

    pnr::MovingStageState<Task> moving;
    std::array<pnr::route_detail::RouteStageReport, 6> reports{};
    router.routeMovingConnections(moving, reports);
    require(router.routeTaskIsComplete(trunk) && router.routeTaskIsComplete(sibling) &&
                router.route_todo.empty() && router.pending_route_todo.empty(),
            "the waiting branch must restore its trunk and complete in the same call");
    require(trunk.from->coord == source && trunk.to->coord == sink &&
                peer.coord == disconnected,
            "restoring a free Takeoff moved an endpoint");
    expectPath(mesh.route(trunk), original);
    mesh.audit();
}

// Check a sibling restores its queued Generic trunk without parking.
// Called by runRoutingEngineRegression() for 7.9_pending_generic_before_sibling.
void case79()
{
    restoreMovingSeed();
}

} // namespace routing_engines
