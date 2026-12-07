#include "Mesh.h"

namespace routing_engines
{

void case833()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{0, 4}, relay{4, 3}, old_sink{7, 4};
    constexpr Coord first_sink{8, 4}, final_sink{8, 5};
    constexpr Coord old_driver{1, 6}, new_driver{5, 4}, shared_landing{6, 4};
    constexpr Coord upstream{2, 7}, data_source{3, 8};
    constexpr int shared_dst = 47, first_input_dst = 45, final_input_dst = 46;
    auto &fixed = mesh.cell(source, "fixed_source", {{"O", true}});
    auto &load = mesh.cell(old_sink, "moving_sink", {{"I0", false}, {"I1", false}}, true);
    auto &driver = mesh.cell(old_driver, "input_driver", {{"I0", false}, {"I1", false}, {"O", true}}, true);
    auto &control = mesh.cell(upstream, "fixed_input", {{"O", true}});
    auto &data = mesh.cell(data_source, "fixed_data", {{"O", true}});
    fixed.outline.fixed = control.outline.fixed = data.outline.fixed = true;
    mesh.packable(first_sink);
    mesh.packable(final_sink);
    mesh.packable(new_driver);

    auto &trunk_net = mesh.net(fixed, "O", load, "I0", "trigger");
    auto &input_net = mesh.net(driver, "O", load, "I1", "other_input");
    auto &control_net = mesh.net(control, "O", driver, "I0", "upstream");
    auto &data_net = mesh.net(data, "O", driver, "I1", "data");
    auto trunk = mesh.task(trunk_net, fixed, load);
    const auto input = mesh.task(input_net, driver, load, "I1");
    const auto control_input = mesh.task(control_net, control, driver);
    const auto data_input = mesh.task(data_net, data, driver, "I1");

    mesh.arc(old_sink, CB_NODE_DST, background_dst, CB_NODE_LOCAL, input_local);
    mesh.line({source, relay, first_sink});
    const auto trigger_route = mesh.line({source, relay, final_sink});
    mesh.jump(old_driver, {2, 6}, output_local, 40, 1, true);

    Route first_input{mesh.pin(new_driver, output_local, true),
                      mesh.jump(new_driver, shared_landing, output_local, shared_dst, 1, true),
                      mesh.jump(shared_landing, first_sink, shared_dst, first_input_dst, 1)};
    mesh.ground(first_input, first_sink, first_input_dst, secondary_local);
    Route resolved_input{mesh.pin(new_driver, output_local, true),
                         mesh.jump(new_driver, final_sink, output_local, final_input_dst, 1, true)};
    mesh.ground(resolved_input, final_sink, final_input_dst, secondary_local);

    const auto control_original = mesh.line({upstream, old_driver});
    Route control_retarget{mesh.pin(upstream, output_local, true),
                           mesh.jump(upstream, shared_landing, output_local, shared_dst, 5, true),
                           mesh.jump(shared_landing, new_driver, shared_dst, landing_node, 5)};
    mesh.ground(control_retarget, new_driver, landing_node);
    constexpr int data_dst = 48;
    Route data_original{mesh.pin(data_source, output_local, true),
                        mesh.jump(data_source, old_driver, output_local, data_dst, 6, true)};
    mesh.ground(data_original, old_driver, data_dst, secondary_local);
    Route data_retarget{mesh.pin(data_source, output_local, true),
                        mesh.jump(data_source, new_driver, output_local, data_dst, 6, true)};
    mesh.ground(data_retarget, new_driver, data_dst, secondary_local);
    mesh.finalize();
    mesh.store(control_input, control_original);
    mesh.store(data_input, data_original);

    std::string reason;
    auto &router = mesh.router;
    const bool complete = router.moveUnfinishedTrunk(trunk, nullptr, &reason);
    require(complete && !router.route_stage_failed, reason);
    require(load.coord == final_sink && driver.coord == new_driver,
            "the parent did not finish at the second sink placement");
    require(router.routeTaskIsComplete(control_input) && router.routeTaskIsComplete(data_input),
            "the parent retry left the relocated driver's inputs disconnected");
    expectPath(mesh.route(trunk), trigger_route);
    expectPath(mesh.route(input), resolved_input);
    expectPath(mesh.route(control_input), control_retarget);
    expectPath(mesh.route(data_input), data_retarget);
    mesh.audit();
}
// Check that another sink placement finishes the inputs of an already relocated driver.
// Called by runRoutingEngineRegression() for 8.33_moving_finishes_nested_inputs_after_parent_retry.

} // namespace routing_engines
