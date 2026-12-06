#include "Mesh.h"
#include "RouteTaskTiming.h"

namespace routing_engines
{

void case75()
{
    Mesh mesh;
    const Coord source{0, 3}, old{9, 3}, selected{4, 3}, output_sink{7, 6};
    auto &driver = mesh.cell(source, "trigger_driver", {{"O", true}});
    driver.outline.fixed = true;
    auto &focus = mesh.cell(old, "focus", {{"I0", false}, {"O", true}}, true);
    auto &load = mesh.cell(output_sink, "deferred_sink", {{"I0", false}});
    auto &trigger_net = mesh.net(driver, "O", focus, "I0", "trigger");
    auto &branch_net = mesh.net(focus, "O", load, "I0", "unattempted_branch");
    auto trigger = mesh.task(trigger_net, driver, focus);
    auto branch = mesh.task(branch_net, focus, load);
    branch.fanout = true;
    mesh.packable(selected);
    const auto input_path = mesh.line({source, {2, 3}, selected});
    const auto output_path = mesh.line({selected, {6, 5}, output_sink});
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_todo.push_back(trigger);
    router.route_todo.push_back(branch);
    pnr::MovingStageState<Task> moving;
    std::array<pnr::route_detail::RouteStageReport, 6> reports{};
    require(branch_net.routes.empty(), "deferred branch already has a physical binding");
    router.routeMovingConnections(moving, reports);
    require(focus.coord == selected, "the trigger did not relocate the deferred branch's driver");
    expectPath(mesh.route(trigger), input_path);
    require(router.routeTaskIsComplete(branch) &&
                reports[pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX].attempted == 1 &&
                router.route_todo.empty() && router.moving_deferred_todo.empty() &&
                router.pending_route_todo.empty(),
            "moving the driver left an unbound output for a separate scheduler attempt");
    expectPath(mesh.route(branch), output_path);
    mesh.audit();
}
// Reproduce relocation of a driver whose next Fanout has no physical binding yet.
// Called by runRoutingEngineRegression for 7.5_moving_preserves_deferred_fanout.

} // namespace routing_engines
