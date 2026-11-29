#include "Mesh.h"
#include "on_return.h"

#include <iostream>
#include <sstream>

namespace routing_engines
{

void case720()
{
    Mesh mesh;
    constexpr Coord source{0, 4}, fork{3, 4}, stable_at{5, 4};
    constexpr Coord sibling_at{4, 5}, waiting_at{4, 3};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &stable = mesh.cell(stable_at, "stable", {{"I0", false}});
    auto &sibling = mesh.cell(sibling_at, "sibling", {{"I0", false}});
    auto &waiting = mesh.cell(waiting_at, "waiting", {{"I0", false}});
    auto &net = mesh.net(driver, "O", stable, "I0", "input");
    mesh.net(driver, "O", sibling, "I0", "input");
    mesh.net(driver, "O", waiting, "I0", "input");
    const auto seed = mesh.task(net, driver, stable);
    auto completed_branch = mesh.task(net, driver, sibling);
    completed_branch.fanout = true;
    auto branch = mesh.task(net, driver, waiting);
    branch.fanout = true;
    const auto trunk = mesh.line({source, fork, stable_at});
    Route expected{trunk[0], trunk[1], mesh.jump(fork, waiting_at, landing_node)};
    mesh.ground(expected, waiting_at, landing_node);
    Route shared{trunk[0], trunk[1], mesh.jump(fork, sibling_at, landing_node)};
    mesh.ground(shared, sibling_at, landing_node);
    mesh.finalize();
    mesh.store(seed, trunk);

    auto &router = mesh.router;
    router.source_route_nets[pnr::sourceRouteKey(&driver, "O")] = {&net};
    router.moving_stage = true;
    require(pnr::route_detail::traceMovingConnection(router, completed_branch),
            "Moving could not install the completed sibling sharing the trunk");
    expectPath(mesh.route(completed_branch), shared);
    std::ostringstream ownership;
    {
        auto *output = std::cout.rdbuf(ownership.rdbuf());
        on_return restore([&] { std::cout.rdbuf(output); });
        require(pnr::route_detail::traceMovingConnection(router, branch), "Moving lost the indexed branch");
    }

    constexpr std::string_view lookup = "OWNER_LOOKUP tile=(0,4) kind=0 node=10";
    const auto log = ownership.str();
    const auto first = log.find(lookup);
    require(first != std::string::npos, "the test did not observe the retained source proof");
    require(log.find(lookup, first + lookup.size()) == std::string::npos,
            "Moving validated the same registered LOCAL through multiple bindings");
    expectPath(mesh.route(seed), trunk);
    expectPath(mesh.route(branch), expected);
    expectPath(mesh.route(completed_branch), shared);
    mesh.audit();
}
// Check that different retained bindings sharing the driver's Takeoff need one proof of its LOCAL.
// Called by runRoutingEngineRegression() for 7.20_moving_validates_retained_prefix_once.

} // namespace routing_engines
