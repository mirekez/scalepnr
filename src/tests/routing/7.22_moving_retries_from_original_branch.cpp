#include "Mesh.h"

namespace routing_engines
{

void case722()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{1, 3}, fork{3, 3}, trunk_sink{3, 1}, old_sink{8, 3};
    const Coord rejected{5, 3}, detour{7, 3}, selected{5, 5}, control{5, 8};
    auto &driver = mesh.cell(source, "trigger_driver", {{"O", true}});
    auto &sibling = mesh.cell(trunk_sink, "trunk_sink", {{"I0", false}});
    auto &input_driver = mesh.cell(control, "control_driver", {{"O", true}});
    driver.outline.fixed = input_driver.outline.fixed = true;
    auto &sink = mesh.cell(old_sink, "moving_sink", {{"I0", false}, {"I1", false}}, true);
    mesh.packable(rejected);
    mesh.packable(detour);
    mesh.packable(selected);

    auto &trigger_net = mesh.net(driver, "O", sibling, "I0", "trigger");
    mesh.net(driver, "O", sink, "I0", "trigger");
    auto &control_net = mesh.net(input_driver, "O", sink, "I1", "control");
    const auto trunk = mesh.task(trigger_net, driver, sibling);
    auto trigger = mesh.task(trigger_net, driver, sink);
    trigger.fanout = true;
    const auto other_input = mesh.task(control_net, input_driver, sink, "I1");

    const auto trunk_route = mesh.line({source, fork, trunk_sink});
    const auto rejected_jump = mesh.jump(fork, rejected, landing_node, landing_node, 1);
    Route rejected_grounding{rejected_jump};
    mesh.ground(rejected_grounding, rejected, landing_node);
    const auto detour_jump = mesh.jump(rejected, detour, landing_node, landing_node, 1);
    Route detour_grounding{detour_jump};
    mesh.ground(detour_grounding, detour, landing_node);

    const auto direct_jump = mesh.jump(fork, selected, landing_node, landing_node, 2);
    Route expected_trigger{trunk_route[0], trunk_route[1], direct_jump};
    mesh.ground(expected_trigger, selected, landing_node);
    Route expected_input{mesh.pin(control, output_local, true),
                         mesh.jump(control, selected, output_local, 48, 1, true)};
    mesh.ground(expected_input, selected, 48, secondary_local);
    Route detour_input{mesh.pin(control, output_local, true),
                       mesh.jump(control, detour, output_local, 47, 2, true)};
    mesh.ground(detour_input, detour, 47, secondary_local);
    mesh.arc(rejected, CB_NODE_DST, background_dst, CB_NODE_LOCAL, secondary_local);
    mesh.finalize();
    mesh.store(trunk, trunk_route);

    auto &router = mesh.router;
    router.moving_stage = true;
    std::string reason;
    require(router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason), reason);
    require(sink.coord == selected, "rejected Grounding became the next branch point");
    expectPath(mesh.route(trigger), expected_trigger);
    expectPath(mesh.route(other_input), expected_input);
    expectPath(mesh.route(trunk), trunk_route);
    require(!mesh.tile(fork).cb.src_busy.nodes.testBit(rejected_jump.jump) &&
            !mesh.tile(rejected).cb.dst_busy.nodes.testBit(landing_node) &&
            !mesh.tile(rejected).isPinNodeLeased(input_local),
            "the rejected trigger left its private leases behind");
    mesh.audit();
}
// Try the original branch after a destination's published Grounding fails its other input.
// Called by runRoutingEngineRegression() for 7.22_moving_retries_from_original_branch.

} // namespace routing_engines
