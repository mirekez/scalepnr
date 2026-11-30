#include "Mesh.h"

namespace routing_engines
{

void case810()
{
    Mesh mesh;
    const Coord source{1, 4}, landing{3, 4}, relay{6, 4}, sink{8, 4}, upstream{1, 7};
    auto &driver = mesh.cell(source, "active_driver", {{"I0", false}, {"O", true}});
    auto &input_load = mesh.cell(sink, "moved_register", {{"I0", false}});
    auto &net = mesh.net(driver, "O", input_load, "I0", "recursive_input");
    auto input = mesh.task(net, driver, input_load);
    auto &parent_driver = mesh.cell(upstream, "parent_driver", {{"O", true}});
    auto &parent_net = mesh.net(parent_driver, "O", driver, "I0", "parent_input");
    const auto parent = mesh.task(parent_net, parent_driver, driver);

    const auto expected = mesh.line({source, landing, relay, sink});
    const auto parent_route = mesh.line({upstream, source}, output_local, input_local, 1);
    const auto victim = occupyJump(mesh, expected[1]);
    mesh.finalize();
    mesh.store(parent, parent_route);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.moving_input_cells.insert(&driver);
    pnr::RouteDesign::BlockingRouteRepair enclosing_move(router, parent, true);
    std::vector<Task> inputs{input};
    std::string reason;
    const auto before = work(Engine::moving_trunk);
    const bool complete = router.moveInputSources(inputs, &reason);
    require(complete, reason);
    require(work(Engine::moving_trunk) == before,
            "recursive input skipped its active driver's placed Takeoff and started a reverse trace");
    require(enclosing_move.finish(true) && driver.coord == source && input_load.coord == sink,
            "recursive input disrupted the active placement");
    expectPath(mesh.route(input), expected);
    expectPath(mesh.route(parent), parent_route);
    expectPath(mesh.route(victim.task), victim.bypass);
    mesh.audit();
}
// Complete a feedback input from its active driver's placement before searching backward.
// Called by runRoutingEngineRegression() for 8.10_recursive_input_reuses_active_driver.

} // namespace routing_engines
