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
    mesh.store(bound, path);
    auto &router = mesh.router;
    require(rtl::sameRouteSource(&physical, "O", &logical, "O") && router.routeTaskIsComplete(bound),
            "expected the physical and logical adapters to share one completed source");
    const auto inputs = router.movingInputTasks(sink, &net);
    require(inputs.size() == 2, "Moving counted a bound pin again through the logical adapter");
    require(inputs.front().from == &physical && inputs.front().to_port == "I0" &&
            router.routeTaskIsComplete(inputs.front()), "Moving lost the existing physical Landing");
    require(inputs.back().from == &logical && inputs.back().to_port == "I1" &&
            !router.routeTaskIsComplete(inputs.back()), "Moving dropped another input of the same source");
    expectPath(mesh.route(bound), path);
}
// Check that each sink pin is counted once when the logical source chain extends past its bound output.
// Called by runRoutingEngineRegression() for 8.196_moving_uses_bound_input_through_source_chain.
} // namespace routing_engines
