#include "Mesh.h"

namespace routing_engines
{

// Retry a moved sink in the original call after its nested trunk exhausts the first driver placement.
// Called by runRoutingEngineRegression() for 8.8_nested_trunk_allows_parent_retry.
void case88()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{0, 4}, relay{4, 4}, old_sink{7, 4};
    const Coord first_sink{8, 4}, final_sink{8, 5};
    const Coord old_driver{1, 6}, first_driver{5, 4}, final_driver{5, 5};
    const Coord upstream{2, 7}, disconnected{6, 6};
    auto &fixed = mesh.cell(source, "fixed_source", {{"O", true}});
    auto &load = mesh.cell(old_sink, "moving_sink", {{"I0", false}, {"I1", false}}, true);
    auto &driver = mesh.cell(old_driver, "input_driver", {{"I0", false}, {"O", true}}, true);
    auto &control = mesh.cell(upstream, "fixed_input", {{"O", true}});
    fixed.outline.fixed = control.outline.fixed = true;
    mesh.packable(first_sink);
    mesh.packable(final_sink);
    mesh.packable(first_driver);
    mesh.packable(final_driver);

    auto &trunk_net = mesh.net(fixed, "O", load, "I0", "trigger");
    auto &input_net = mesh.net(driver, "O", load, "I1", "other_input");
    auto &control_net = mesh.net(control, "O", driver, "I0", "upstream");
    auto trunk = mesh.task(trunk_net, fixed, load);
    auto input = mesh.task(input_net, driver, load, "I1");
    auto control_input = mesh.task(control_net, control, driver);

    mesh.arc(old_sink, CB_NODE_DST, background_dst, CB_NODE_LOCAL, input_local);
    mesh.line({source, relay, first_sink});
    const auto trigger_route = mesh.line({source, relay, final_sink});
    mesh.jump(old_driver, {2, 6}, output_local, 40, 1, true);

    Route first_input{mesh.pin(first_driver, output_local, true),
                      mesh.jump(first_driver, first_sink, output_local, 45, 1, true)};
    mesh.ground(first_input, first_sink, 45, secondary_local);
    Route resolved_input{mesh.pin(final_driver, output_local, true),
                         mesh.jump(final_driver, final_sink, output_local, 45, 1, true)};
    mesh.ground(resolved_input, final_sink, 45, secondary_local);
    mesh.line({disconnected, first_driver});
    const auto upstream_route = mesh.line({upstream, final_driver});
    mesh.finalize();

    std::string reason;
    auto &router = mesh.router;
    const bool complete = router.moveUnfinishedTrunk(trunk, nullptr, &reason);
    require(complete && !router.route_stage_failed, reason);
    require(load.coord == final_sink && driver.coord == final_driver,
            "the parent did not continue to a placement with reachable inputs");
    expectPath(mesh.route(trunk), trigger_route);
    expectPath(mesh.route(input), resolved_input);
    expectPath(mesh.route(control_input), upstream_route);
    require(router.route_todo.empty() && router.pending_route_todo.empty() &&
                router.fanout_route_todo.empty() && router.moving_deferred_todo.empty() &&
                router.moving_destination_todo.empty(),
            "the nested move sent unfinished work to a scheduler queue");
    mesh.audit();
}

} // namespace routing_engines
