#include "Mesh.h"
#include "RouteTaskTiming.h"

namespace routing_engines
{

void case736()
{
    Mesh mesh;
    const Coord source{1, 4}, sink{8, 4}, peer{1, 6}, alternative{7, 4};
    auto task = connection(mesh, source, sink);
    auto &sibling = mesh.cell(peer, "sibling", {{"I0", false}});
    mesh.net(*task.from, "O", sibling, "I0", "request");
    auto seed = mesh.task(*task.net, *task.from, sibling);
    const auto old_seed = mesh.line({source, peer});
    const auto new_seed = mesh.line({alternative, peer}, output_local, input_local, 1);
    const auto expected = mesh.line({alternative, sink});
    mesh.packable(alternative);
    mesh.finalize();
    mesh.store(seed, old_seed);
    task.fanout = true;
    task.attempt = 1;

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_todo.push_back(task);
    pnr::MovingStageState<Task> moving;
    std::array<pnr::route_detail::RouteStageReport, 6> reports{};
    router.routeMovingConnections(moving, reports);

    require(router.routeTaskIsComplete(task), "the scheduler did not recover the blocked Fanout");
    require(task.from->coord == alternative && task.to->coord == sink &&
                sibling.coord == peer && router.moving_focus_inst == nullptr,
            "the source move or its recursive reconnection shifted an unrelated endpoint");
    expectPath(mesh.route(task), expected);
    require(router.routeTaskIsComplete(seed) && router.route_todo.empty() &&
                router.moving_deferred_todo.empty() && router.pending_route_todo.empty(),
            "the relocated driver left its existing sibling for a later scheduler attempt");
    expectPath(mesh.route(seed), new_seed);
    mesh.audit();
}
// Move the upstream driver after the scheduler exhausts its sink and placed recovery paths.
// Called by runRoutingEngineRegression() for 7.36_moving_relocates_driver_after_sink_exhaustion.

} // namespace routing_engines
