#include "Mesh.h"
#include "RouteSource.h"

namespace routing_engines
{
void case8196()
{
    Mesh mesh;
    constexpr Coord start{2, 4}, end{6, 4};
    auto &driver = mesh.cell(start, "driver", {{"O", true}});
    auto &physical = mesh.cell(start, "bound_adapter", {{"I0", false}, {"O", true}});
    auto &logical = mesh.cell(start, "logical_adapter", {{"I0", false}, {"O", true}});
    auto &sink = mesh.cell(end, "receiver", {{"I0", false}, {"I1", false}});
    physical.cell_ref->attributes["scalepnr_passthrough"] = "source";
    logical.cell_ref->attributes["scalepnr_passthrough"] = "source";
    mesh.net(driver, "O", physical, "I0", "driver_to_bound").void_net = true;
    mesh.net(physical, "O", logical, "I0", "bound_to_logical").void_net = true;
    auto &net = mesh.net(logical, "O", sink, "I0", "enable");
    mesh.net(logical, "O", sink, "I1", "enable");
    const auto bound = mesh.task(net, physical, sink, "I0");
    const auto path = mesh.line({start, end}, output_local, input_local, 1);
    mesh.finalize();
    auto &router = mesh.router;
    pnr::RouteDesign::MovedRouteConnections incident;
    incident.inputs = router.movingInputTasks(sink, &net);
    require(incident.inputs.size() == 2, "expected two logical inputs before attachment");
    auto queued = mesh.task(net, driver, sink, "I0");
    queued.fanout = true;
    router.fanout_route_todo.push_back(queued);
    rtl::Inst *cluster[] = {&sink};
    router.collectMovedConnections(cluster, Task{}, incident);
    require(incident.inputs.size() == 2 && incident.inputs.front().from == &logical,
            "a queued upstream copy added a second route request for the same input");
    router.fanout_route_todo.clear();

    const auto pending = sink.wires.size();
    sink.wires.emplace_back();
    net.appendRouteBinding({&sink, pending, &logical, &sink, "O", "I0", bound.net_name});
    const auto pending_id = net.routes.back().route_id;
    mesh.store(bound, path);
    require(net.routes.size() == 1 && net.routes.front().route_id == pending_id &&
            net.routes.front().from == &physical,
            "attaching from the earlier output left an empty generated output binding");
    require(rtl::sameRouteSource(&physical, "O", &logical, "O") && router.routeTaskIsComplete(bound),
            "expected the physical and logical adapters to share one completed source");
    const auto inputs = router.movingInputTasks(sink, &net);
    require(inputs.size() == 2, "Moving counted a bound pin again through the logical adapter");
    require(inputs.front().from == &physical && inputs.front().to_port == "I0" &&
            router.routeTaskIsComplete(inputs.front()), "Moving lost the existing physical Landing");
    require(inputs.back().from == &logical && inputs.back().to_port == "I1" &&
            !router.routeTaskIsComplete(inputs.back()), "Moving dropped another input of the same source");
    expectPath(mesh.route(bound), path);

    // Moving the driver just completed I0 through the adapter. The stage
    // still names the original driver for both this input and the other pin.
    rtl::Inst *moved_driver[] = {&driver, &physical};
    auto sibling = mesh.task(net, driver, sink, "I1");
    router.route_todo.push_back(queued);
    router.route_todo.push_back(sibling);
    pnr::RouteDesign::MovedRouteConnections displaced;
    router.collectMovedConnections(moved_driver, bound, displaced);
    require(displaced.outputs.size() == 1 && displaced.outputs.front().to_port == "I1",
            "Moving collected the completed trigger through its original driver as another output");
    router.route_todo.clear();

    const auto live_id = net.routes.front().route_id;
    const auto empty = sink.wires.size();
    sink.wires.emplace_back();
    net.appendRouteBinding({&sink, empty, &logical, &sink, "O", "I0", bound.net_name});
    const auto stale_id = net.routes.back().route_id;
    require(fpga::retargetNetRouteSourceBindings(net, &logical, "O", &physical, "O") == 1 &&
            net.routes.size() == 1 && net.findRouteBindingById(live_id) == 0 &&
            net.findRouteBindingById(stale_id) >= net.routes.size() && router.routeTaskIsComplete(bound),
            "source retargeting left an empty duplicate beside a completed input");
    expectPath(mesh.route(bound), path);
    mesh.audit();
}
// Check that each sink pin is counted once when the logical source chain extends past its bound output.
// Called by runRoutingEngineRegression() for 8.196_moving_uses_bound_input_through_source_chain.
} // namespace routing_engines
