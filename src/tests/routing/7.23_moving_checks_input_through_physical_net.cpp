#include "Mesh.h"
#include "route/RouteHelpers.h"

namespace routing_engines
{

void case723()
{
    Mesh mesh;
    const Coord source{1, 3}, fork{3, 3}, trunk_sink{3, 1};
    const Coord old_sink{8, 3}, new_sink{5, 3};
    auto &driver = mesh.cell(source, "trigger_driver", {{"O", true}});
    auto &sibling = mesh.cell(trunk_sink, "trunk_sink", {{"I0", false}});
    auto &sink = mesh.cell(old_sink, "moving_sink", {{"I0", false}}, true);
    driver.outline.fixed = true;
    mesh.packable(new_sink);
    auto &logical_net = mesh.net(driver, "O", sibling, "I0", "logical_alias");
    mesh.net(driver, "O", sink, "I0", "logical_alias");
    auto &physical_net = mesh.module->nets.emplace_back();
    physical_net.name = "physical";
    physical_net.designators = logical_net.designators;
    const int designator = sink.conns.front().port_ref->designator;
    require(pnr::findNetByDesignator(sink, designator) == &logical_net,
            "the moved input must resolve to the logical alias");
    const auto trunk = mesh.task(physical_net, driver, sibling);
    auto trigger = mesh.task(physical_net, driver, sink);
    trigger.fanout = true;

    const auto trunk_route = mesh.line({source, fork, trunk_sink});
    const auto branch = mesh.jump(fork, new_sink, landing_node, landing_node, 1);
    Route expected{trunk_route[0], trunk_route[1], branch};
    mesh.ground(expected, new_sink, landing_node);
    mesh.finalize();
    mesh.store(trunk, trunk_route);

    mesh.router.moving_stage = true;
    std::string reason;
    const bool complete = mesh.router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(complete, "the logical alias caused a second search on the grounded input: " + reason);
    require(sink.coord == new_sink && mesh.router.routeTaskIsComplete(trigger),
            "Moving did not keep the first placement's physical route");
    expectPath(mesh.route(trigger), expected);
    expectPath(mesh.route(trunk), trunk_route);
    require(logical_net.routes.empty() && mesh.tile(new_sink).isPinNodeLeased(input_local),
            "the alias acquired a separate binding or displaced the original lease");
    mesh.audit();
}
// Finish a moved input through its bound physical Net when its logical designator names an alias.
// Called by runRoutingEngineRegression() for 7.23_moving_checks_input_through_physical_net.

} // namespace routing_engines
