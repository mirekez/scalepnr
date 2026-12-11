#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case724()
{
    Mesh mesh;
    constexpr Coord source{1, 3}, fork{3, 3}, trunk_sink{3, 1};
    constexpr Coord old_sink{8, 3}, rejected{5, 3}, selected{5, 5};
    constexpr Coord load{8, 8}, island{6, 2};
    auto &driver = mesh.cell(source, "trigger_driver", {{"O", true}});
    auto &sibling = mesh.cell(trunk_sink, "trunk_sink", {{"I0", false}});
    auto &sink = mesh.cell(old_sink, "moving_sink", {{"I0", false}, {"O", true}}, true);
    auto &output_load = mesh.cell(load, "fixed_output_load", {{"I0", false}});
    driver.outline.fixed = output_load.outline.fixed = true;
    mesh.packable(rejected);
    mesh.packable(selected);

    auto &trigger_net = mesh.net(driver, "O", sibling, "I0", "trigger");
    mesh.net(driver, "O", sink, "I0", "trigger");
    auto &output_net = mesh.net(sink, "O", output_load, "I0", "displaced_output");
    const auto trunk = mesh.task(trigger_net, driver, sibling);
    auto trigger = mesh.task(trigger_net, driver, sink);
    trigger.fanout = true;
    const auto output = mesh.task(output_net, sink, output_load);

    const auto trunk_route = mesh.line({source, fork, trunk_sink});
    const auto rejected_jump = mesh.jump(fork, rejected, landing_node, landing_node, 1);
    Route rejected_grounding{rejected_jump};
    mesh.ground(rejected_grounding, rejected, landing_node);
    const auto isolated_jump = mesh.jump(rejected, island, output_local, landing_node, 0, true);
    Route expected_trigger{trunk_route[0], trunk_route[1],
                           mesh.jump(fork, selected, landing_node, landing_node, 2)};
    mesh.ground(expected_trigger, selected, landing_node);
    const auto expected_output = mesh.line({selected, load});
    const auto old_output = mesh.line({old_sink, load});
    mesh.finalize();
    mesh.store(trunk, trunk_route);
    mesh.store(output, old_output);

    auto &router = mesh.router;
    router.moving_stage = true;
    std::string reason;
    require(router.moveUnfinishedCell(trigger, nullptr, &trigger, &reason), reason);
    require(sink.coord == selected && output_load.coord == load,
            "the output failure did not lead to a different parent placement");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &decision)
    {
        return decision.contains("SCAN phase=indexed_branches") &&
            decision.contains("recursive_connection_failure=\"recursive output") &&
            decision.ends_with(" initial_depth=2");
    }), "the retry forgot the prior one-JUMP sink placement trace");
    // Match the retried trigger's first open search at two JUMPs.
    // Called by any_of() to inspect the recorded Moving decisions.
    expectPath(mesh.route(trigger), expected_trigger);
    expectPath(mesh.route(output), expected_output);
    expectPath(mesh.route(trunk), trunk_route);
    require(!mesh.tile(fork).cb.src_busy.nodes.testBit(rejected_jump.jump) &&
            !mesh.tile(rejected).isPinNodeLeased(input_local) &&
            !mesh.tile(rejected).cb.src_busy.nodes.testBit(isolated_jump.jump),
            "the rejected parent position kept private route leases");
    require(router.route_todo.empty() && router.pending_route_todo.empty() &&
                router.fanout_route_todo.empty() && router.moving_deferred_todo.empty() &&
                router.moving_destination_todo.empty(),
            "the destination move sent its displaced output to a scheduler queue");
    mesh.audit();
}
// Retry the parent destination in the same call after its first placement isolates a displaced output.
// Called by runRoutingEngineRegression() for 7.24_moving_retries_after_displaced_output.

} // namespace routing_engines
