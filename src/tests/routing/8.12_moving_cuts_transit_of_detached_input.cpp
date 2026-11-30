#include "Mesh.h"

namespace routing_engines
{

void case812()
{
    Mesh mesh;
    const Coord old{1, 4}, selected{2, 4}, relay{4, 4}, approach{6, 4}, sink{8, 4};
    const Coord upstream{1, 8}, input_relay{3, 7};
    constexpr int old_arrival = 64, old_grounding = 65;
    auto &driver = mesh.cell(old, "driver", {{"I0", false}, {"O", true}}, true);
    auto &receiver = mesh.cell(sink, "sink", {{"I0", false}});
    receiver.outline.fixed = true;
    auto &control = mesh.cell(upstream, "control", {{"O", true}});
    control.outline.fixed = true;
    auto &net = mesh.net(driver, "O", receiver, "I0", "trigger");
    auto &input_net = mesh.net(control, "O", driver, "I0", "driver_input");
    auto task = mesh.task(net, driver, receiver);
    const auto input = mesh.task(input_net, control, driver);
    mesh.packable(selected);

    const auto expected = mesh.line({selected, relay, approach, sink});
    Route old_input{mesh.pin(upstream, output_local, true),
                    mesh.jump(upstream, selected, output_local, old_arrival, 1, true),
                    mesh.jump(selected, relay, old_arrival, landing_node),
                    mesh.jump(relay, old, landing_node, old_grounding, 3)};
    mesh.ground(old_input, old, old_grounding);
    const auto new_input = mesh.line({upstream, input_relay, selected}, output_local, input_local, 3);
    const auto victim = occupyJump(mesh, expected[3], true);
    mesh.finalize();
    mesh.tile(selected).packing_input_limit = 2;
    mesh.store(input, old_input);

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    std::string reason;
    const bool complete = router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(complete, reason);
    require(driver.coord == selected && router.routeTaskIsComplete(input),
            "the move did not replace the detached input's old transit");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(input), new_input);
    if (!router.routeTaskIsComplete(victim.task))
        routeReleasedTransit(mesh, victim.task, victim.bypass, true);
    expectPath(mesh.route(victim.task), victim.bypass);
    mesh.audit();
}
// Preempt a retained input's transit after moving the input's sink onto its former transit Crossbar.
// Called by runRoutingEngineRegression() for 8.12_moving_cuts_transit_of_detached_input.

} // namespace routing_engines
