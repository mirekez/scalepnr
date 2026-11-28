#include "Mesh.h"

namespace routing_engines
{

void case77()
{
    Mesh mesh;
    const Coord old{1, 3}, selected{3, 5}, fork{5, 5}, sink{8, 5}, sibling{5, 2};
    auto &driver = mesh.cell(old, "driver", {{"O", true}}, true);
    auto &receiver = mesh.cell(sink, "focused_sink", {{"I0", false}});
    auto &load = mesh.cell(sibling, "sibling", {{"I0", false}});
    receiver.outline.fixed = true;
    mesh.packable(selected);
    auto &net = mesh.net(driver, "O", receiver, "I0", "signal");
    mesh.net(driver, "O", load, "I0", "signal");
    const auto trigger = mesh.task(net, driver, receiver);
    auto displaced = mesh.task(net, driver, load);
    mesh.store(displaced, mesh.line({old, {3, 3}, sibling}));
    const auto trunk_path = mesh.line({selected, fork, sink});
    Route branch_path{trunk_path[0], trunk_path[1], mesh.jump(fork, sibling, landing_node)};
    mesh.ground(branch_path, sibling, landing_node);
    mesh.finalize();

    mesh.router.moving_stage = true;
    std::vector<Task> inputs{trigger};
    std::string reason;
    const bool routed = mesh.router.moveInputSources(inputs, &reason);
    require(routed, reason);
    require(driver.coord == selected, "the fixed sink did not require driver relocation");
    expectPath(mesh.route(trigger), trunk_path);
    require(mesh.router.fanout_route_todo.empty(), "a displaced output went back to the finished Fanouts stage");
    auto &deferred = mesh.router.moving_deferred_todo;
    require(deferred.size() == 1 && deferred.front().to == &load && deferred.front().fanout,
            "Moving destinations did not receive the displaced sibling");
    require(mesh.router.routeTaskOrFail(deferred.front(), "Moving destinations", 80, true, true),
            "the displaced sibling did not route from the new Takeoff");
    expectPath(mesh.route(displaced), branch_path);
    mesh.audit();
}
// Verify that outputs displaced by a recursive trunk move reach the current destination stage.
// Called by runRoutingEngineRegression for 7.7_nested_trunk_displaced_fanout.

} // namespace routing_engines
