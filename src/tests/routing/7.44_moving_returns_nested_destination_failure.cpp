#include "Mesh.h"

namespace routing_engines
{

void case744()
{
    Mesh mesh;
    constexpr Coord source{1, 3}, fork{3, 3}, trunk_sink{3, 1};
    constexpr Coord old_parent{8, 3}, first_parent{5, 3}, final_parent{5, 5};
    constexpr Coord old_child{8, 6}, first_child{6, 2}, final_child{7, 6};
    constexpr Coord island{7, 1}, load{8, 8};
    auto &driver = mesh.cell(source, "trigger_driver", {{"O", true}});
    auto &sibling = mesh.cell(trunk_sink, "trunk_sink", {{"I0", false}});
    auto &parent = mesh.cell(old_parent, "parent", {{"I0", false}, {"O", true}}, true);
    auto &child = mesh.cell(old_child, "child", {{"I0", false}, {"O", true}}, true);
    auto &sink = mesh.cell(load, "fixed_load", {{"I0", false}});
    driver.outline.fixed = sink.outline.fixed = true;
    mesh.packable(first_parent);
    mesh.packable(final_parent);
    mesh.packable(first_child);
    mesh.packable(final_child);

    auto &trigger_net = mesh.net(driver, "O", sibling, "I0", "trigger");
    mesh.net(driver, "O", parent, "I0", "trigger");
    auto &child_net = mesh.net(parent, "O", child, "I0", "child_input");
    auto &output_net = mesh.net(child, "O", sink, "I0", "child_output");
    const auto trunk = mesh.task(trigger_net, driver, sibling);
    auto trigger = mesh.task(trigger_net, driver, parent);
    trigger.fanout = true;
    const auto child_input = mesh.task(child_net, parent, child);
    const auto output = mesh.task(output_net, child, sink);

    const auto trunk_path = mesh.line({source, fork, trunk_sink});
    const auto rejected_jump = mesh.jump(fork, first_parent, landing_node, landing_node, 1);
    Route rejected_grounding{rejected_jump};
    mesh.ground(rejected_grounding, first_parent, landing_node);

    Route expected_trigger{trunk_path[0], trunk_path[1],
                            mesh.jump(fork, final_parent, landing_node, landing_node, 2)};
    mesh.ground(expected_trigger, final_parent, landing_node);
    const auto rejected_input = mesh.line({first_parent, first_child});
    mesh.jump(first_child, island, output_local, landing_node, 0, true);
    const auto expected_input = mesh.line({final_parent, final_child});
    const auto expected_output = mesh.line({final_child, load});
    const auto old_input = mesh.line({old_parent, old_child});
    const auto old_output = mesh.line({old_child, load});
    mesh.finalize();
    mesh.store(trunk, trunk_path);
    mesh.store(child_input, old_input);
    mesh.store(output, old_output);

    auto &router = mesh.router;
    router.moving_stage = true;
    std::string reason;
    const bool completed = router.moveUnfinishedCell(trigger, nullptr, &trigger, &reason);
    require(completed, reason);
    require(!router.route_stage_failed && parent.coord == final_parent && child.coord == final_child,
            "a downstream output failure prevented the enclosing placement retry");
    require(router.routeTaskIsComplete(trigger), "the trigger stayed incomplete");
    require(router.routeTaskIsComplete(child_input), "the nested input stayed incomplete");
    expectPath(mesh.route(trigger), expected_trigger);
    expectPath(mesh.route(child_input), expected_input);
    if (!router.routeTaskIsComplete(output))
    {
        const auto &restarts = router.repair_restart_todo;
        require(restarts.size() == 1 && restarts.front().net == output.net &&
                    restarts.front().from == output.from && restarts.front().to == output.to,
                "the nested output stayed incomplete without its Repair restart");
        std::vector<Task> deferred_sources;
        const auto batch = router.routeRepairRestarts("Moving Trunks", 64, true, nullptr, deferred_sources);
        require(!batch.failed && batch.attempted == 1 && batch.completed == 1,
                "the original output did not complete through Repair restart");
    }
    expectPath(mesh.route(output), expected_output);
    expectPath(mesh.route(trunk), trunk_path);
    require(router.repair_restart_todo.empty(), "the completed output stayed in the Repair queue");
    require(!mesh.tile(fork).cb.src_busy.nodes.testBit(rejected_jump.jump) &&
            !mesh.tile(first_parent).cb.src_busy.nodes.testBit(rejected_input[1].jump) &&
            !mesh.tile(first_child).isPinNodeLeased(input_local),
            "the rejected chain kept private route leases");
    mesh.audit();
}

// Retry a parent after a published downstream placement leaves its output unrouted.
// Called by runRoutingEngineRegression() for 7.44_moving_returns_nested_destination_failure.

} // namespace routing_engines
