#include "Mesh.h"
#include "RouteTaskTiming.h"

namespace routing_engines
{

void case849()
{
    Mesh mesh;
    const Coord requester_driver{1, 1}, requester_sink{3, 1};
    const Coord old_driver{1, 4}, dead_end{3, 4}, new_driver{5, 6}, sink{8, 6};
    auto requester = connection(mesh, requester_driver, requester_sink);
    auto &driver = mesh.cell(old_driver, "displaced_driver", {{"O", true}}, true);
    auto &load = mesh.cell(sink, "fixed_load", {{"I0", false}});
    load.outline.fixed = true;
    auto &net = mesh.net(driver, "O", load, "I0", "displaced_trunk");
    const auto displaced = mesh.task(net, driver, load);
    mesh.packable(new_driver);
    const auto requester_path = mesh.line({requester_driver, requester_sink});
    const auto displaced_path = mesh.line({new_driver, sink});
    Route retained{mesh.pin(old_driver, output_local, true),
                   mesh.jump(old_driver, dead_end, output_local, landing_node, 0, true)};
    mesh.finalize();
    mesh.store(requester, requester_path);
    const size_t binding = mesh.store(displaced, retained);

    auto &router = mesh.router;
    router.route_progress_stage = pnr::route_detail::BASIC_STAGE_INDEX;
    router.route_progress_stage_name = "Basic routing";
    pnr::RouteDesign::ActiveRouteRequest active(router, requester, true);
    router.rememberCutRoute(net, binding);
    require(fpga::discardNetBranch(net, binding), "the displaced binding did not release its old prefix");
    require(active.finish(true) && router.routeTaskIsComplete(displaced),
            "Basic returned with an unfinished displaced trunk");
    require(driver.coord == new_driver && load.coord == sink,
            "the displaced trunk did not reach the fixed sink from its new driver placement");
    require(!router.moving_stage && router.route_progress_stage == pnr::route_detail::BASIC_STAGE_INDEX &&
                router.pending_route_todo.empty() && router.moving_deferred_todo.empty(),
            "displaced-trunk recovery did not restore the enclosing search");
    expectPath(mesh.route(requester), requester_path);
    expectPath(mesh.route(displaced), displaced_path);
    mesh.audit();
}
// Reconnect a displaced trunk within the successful Basic request that invalidated it.
// Called by runRoutingEngineRegression() for 8.49_moving_reconnects_displaced_basic_trunk.

} // namespace routing_engines
