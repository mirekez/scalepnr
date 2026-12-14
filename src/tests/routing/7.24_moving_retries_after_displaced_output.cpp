#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

static void checkDisplacedOutput(bool retained_trunk)
{
    Mesh mesh;
    constexpr Coord source{1, 3}, fork{3, 3}, trunk_sink{3, 1};
    constexpr Coord old_sink{8, 3}, selected{5, 5};
    constexpr Coord load{8, 8}, island{6, 2};
    const Coord rejected = retained_trunk ? Coord{5, 3} : fork;
    auto &driver = mesh.cell(source, "trigger_driver", {{"O", true}});
    auto &sibling = mesh.cell(trunk_sink, "trunk_sink", {{"I0", false}});
    auto &sink = mesh.cell(old_sink, "moving_sink", {{"I0", false}, {"O", true}}, true);
    auto &output_load = mesh.cell(load, "fixed_output_load", {{"I0", false}});
    driver.outline.fixed = output_load.outline.fixed = true;
    mesh.packable(rejected);
    mesh.packable(selected);

    auto &trigger_net = retained_trunk ? mesh.net(driver, "O", sibling, "I0", "trigger")
                                      : mesh.net(driver, "O", sink, "I0", "trigger");
    if (retained_trunk)
        mesh.net(driver, "O", sink, "I0", "trigger");
    auto &output_net = mesh.net(sink, "O", output_load, "I0", "displaced_output");
    const auto trunk = mesh.task(trigger_net, driver, sibling);
    auto trigger = mesh.task(trigger_net, driver, sink);
    trigger.fanout = retained_trunk;
    const auto output = mesh.task(output_net, sink, output_load);

    const auto trunk_route = retained_trunk ? mesh.line({source, fork, trunk_sink})
                                            : mesh.line({source, fork});
    int rejected_exit = -1;
    if (retained_trunk)
    {
        const auto rejected_jump = mesh.jump(fork, rejected, landing_node, landing_node, 1);
        Route rejected_grounding{rejected_jump};
        mesh.ground(rejected_grounding, rejected, landing_node);
        rejected_exit = rejected_jump.jump;
    }
    const auto isolated_jump = mesh.jump(rejected, island, output_local, landing_node, 0, true);
    Route expected_trigger{trunk_route[0], trunk_route[1],
                           mesh.jump(fork, selected, landing_node, landing_node, 2)};
    mesh.ground(expected_trigger, selected, landing_node);
    const auto expected_output = mesh.line({selected, load});
    const auto old_output = mesh.line({old_sink, load});
    mesh.finalize();
    if (retained_trunk)
        mesh.store(trunk, trunk_route);
    mesh.store(output, old_output);

    auto &router = mesh.router;
    router.moving_stage = true;
    std::string reason;
    require(router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason), reason);
    require(sink.coord == selected && output_load.coord == load,
            "the output failure did not lead to a different parent placement");
    const auto trigger_label = " net=\"" + trigger.net_name + "\"";
    require(std::ranges::any_of(router.failure_decisions, [&](const auto &decision)
    {
        return decision.contains("MOVING_SINK_RESUME" + trigger_label) &&
               decision.ends_with("placement_hops=1");
    }), "the rejected one-JUMP candidate did not return to its active Forward trace");
    // Find the return from the rejected one-JUMP placement.
    // Called by any_of() to inspect the Moving decisions.
    require(std::ranges::count_if(router.failure_decisions, [&](const auto &decision)
    {
        return decision.contains("SCAN phase=indexed_branches" + trigger_label) &&
               decision.ends_with("fixed_sink=false");
    }) == 1, "the destination move started another open placement scan");
    // Count the open Forward placement passes from the retained tree.
    // Called by count_if() to distinguish the open pass from fixed-site retraces.
    expectPath(mesh.route(trigger), expected_trigger);
    expectPath(mesh.route(output), expected_output);
    if (retained_trunk)
    {
        expectPath(mesh.route(trunk), trunk_route);
        require(!mesh.tile(fork).cb.src_busy.nodes.testBit(rejected_exit),
                "the rejected fork kept its private Takeoff");
    }
    else
    {
        require(std::ranges::any_of(router.failure_decisions, [&](const auto &decision)
        {
            return decision.contains("SCAN phase=new_trigger_prefix" + trigger_label) &&
                   decision.contains("success=true");
        }), "the trigger did not continue from its newly retained Takeoff");
        // Find the completed Forward search from the trigger's first committed JUMP.
        // Called by any_of() when the initial driver had no route tree.
    }
    require(!mesh.tile(rejected).isPinNodeLeased(input_local) &&
            !mesh.tile(rejected).cb.src_busy.nodes.testBit(isolated_jump.jump),
            "the rejected parent position kept private route leases");
    require(router.route_todo.empty() && router.pending_route_todo.empty() &&
                router.fanout_route_todo.empty() && router.moving_deferred_todo.empty() &&
                router.moving_destination_todo.empty(),
            "the destination move sent its displaced output to a scheduler queue");
    mesh.audit();
}
// Reject a reached sink whose displaced output has no route, then finish from the live trigger tree.
// Called by case724() with a preexisting trunk and with a newly retained first JUMP.

void case724()
{
    checkDisplacedOutput(true);
    checkDisplacedOutput(false);
}
// Check both retained-prefix paths after a displaced output rejects a reached sink.
// Called by runRoutingEngineRegression() for 7.24_moving_retries_after_displaced_output.

} // namespace routing_engines
