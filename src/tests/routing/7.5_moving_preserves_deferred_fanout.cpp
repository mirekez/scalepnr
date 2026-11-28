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
    router.moving_deferred_todo.push_back(branch);
    pnr::MovingStageState<Task> moving;
    std::array<pnr::route_detail::RouteStageReport, 6> reports{};
    int low_progress = 0;
    require(branch_net.routes.empty(), "deferred branch already has a physical binding");
    router.performMovingRelocation(moving, low_progress, reports, [](const char *) {});
    require(focus.coord == selected, "the trigger did not relocate the deferred branch's driver");
    expectPath(mesh.route(trigger), input_path);
    require(router.moving_deferred_todo.size() == 1 &&
                router.moving_deferred_todo.front().to == &load,
            "moving the driver erased the pending Fanout before its first route attempt");
    require(router.routeNetTask(router.moving_deferred_todo.front()),
            "the preserved branch could not route from its relocated driver");
    expectPath(mesh.route(branch), output_path);
    mesh.audit();
}
// Reproduce relocation of a driver whose next Fanout has no physical binding yet.
// Called by runRoutingEngineRegression for 7.5_moving_preserves_deferred_fanout.

} // namespace routing_engines
