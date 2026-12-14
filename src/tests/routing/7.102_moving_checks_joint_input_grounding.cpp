#include "Mesh.h"
#include "RouteMoving.h"

namespace routing_engines
{

static void chooseCompatibleGroundings()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{0, 3}, branch{2, 3}, rejected{4, 3}, selected{5, 3}, old{9, 3};
    constexpr Coord first_source{0, 5}, second_source{0, 7};
    constexpr int shared_dst = 74, alternate_dst = 75, third_local = 22;

    auto &driver = mesh.cell(source, "trigger", {{"O", true}});
    auto &first = mesh.cell(first_source, "first_input", {{"O", true}});
    auto &second = mesh.cell(second_source, "second_input", {{"O", true}});
    auto &sink = mesh.cell(old, "sink", {{"I0", false}, {"I1", false}, {"I2", false}}, true);
    auto task = mesh.task(mesh.net(driver, "O", sink, "I0", "trigger_net"), driver, sink);
    auto first_task = mesh.task(mesh.net(first, "O", sink, "I1", "first_net"), first, sink, "I1");
    auto second_task = mesh.task(mesh.net(second, "O", sink, "I2", "second_net"), second, sink, "I2");

    for (const Coord candidate : {rejected, selected})
    {
        mesh.packable(candidate);
        mesh.tile(candidate).tile_type->pin_map.nodes[{"LUT6", "I2", 3}].setBit(third_local);
        mesh.arc(candidate, CB_NODE_DST, shared_dst, CB_NODE_LOCAL, secondary_local);
        mesh.arc(candidate, CB_NODE_DST, shared_dst, CB_NODE_LOCAL, third_local);
    }
    mesh.tile(old).tile_type->pin_map.nodes[{"LUT6", "I2", 3}].setBit(third_local);

    mesh.jump(branch, rejected, landing_node);
    mesh.arc(rejected, CB_NODE_DST, landing_node, CB_NODE_LOCAL, input_local);
    mesh.jump(first_source, rejected, output_local, shared_dst, 0, true);
    mesh.jump(second_source, rejected, output_local, shared_dst, 0, true);

    const auto trigger_route = mesh.line({source, branch, selected});
    Route first_route{mesh.pin(first_source, output_local, true),
                      mesh.jump(first_source, selected, output_local, alternate_dst, 0, true)};
    mesh.ground(first_route, selected, alternate_dst, secondary_local);
    Route second_route{mesh.pin(second_source, output_local, true),
                       mesh.jump(second_source, selected, output_local, shared_dst, 0, true)};
    mesh.ground(second_route, selected, shared_dst, third_local);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    std::string reason;
    require(router.moveSinkAndReconnect(task, nullptr, &task, &reason), reason);
    require(sink.coord == selected, "Moving did not select the jointly groundable position");
    const auto bad_placement = pnr::movingPlacementKey(rejected.x, rejected.y, 3);
    for (const auto &[cell, positions] : router.move_tried_placements)
        require(std::ranges::find(positions, bad_placement) == positions.end(),
                "Moving selected a position whose two inputs could only use the same DST");
    expectPath(mesh.route(task), trigger_route);
    expectPath(mesh.route(first_task), first_route);
    expectPath(mesh.route(second_task), second_route);
    mesh.audit();
}
// Reject a packed sink whose two remaining inputs compete for one arrival.
// Called by case7102().

static void reconnectReservedInputFromNestedMove()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{0, 3}, old_sink{9, 3}, new_sink{5, 3};
    constexpr Coord old_driver{1, 6}, new_driver{4, 6};
    constexpr Coord old_fanout{7, 7}, new_fanout{7, 5};
    constexpr Coord old_input_relay{4, 4};
    constexpr int third_local = 22;
    constexpr int first_input_dst = 45, second_input_dst = 46;

    auto &driver = mesh.cell(source, "trigger_driver", {{"O", true}});
    auto &sink = mesh.cell(old_sink, "held_sink",
                           {{"I0", false}, {"I1", false}, {"I2", false}}, true);
    auto &first = mesh.cell(old_driver, "first_input_driver", {{"O", true}}, true);
    auto &second = mesh.cell(old_fanout, "second_input_driver", {{"I0", false}, {"O", true}}, true);
    driver.outline.fixed = true;
    for (const auto tile : {new_sink, new_driver, new_fanout})
        mesh.packable(tile);
    for (const auto tile : {old_sink, new_sink})
        mesh.tile(tile).tile_type->pin_map.nodes[{"LUT6", "I2", 3}].setBit(third_local);

    auto trigger = mesh.task(mesh.net(driver, "O", sink, "I0", "trigger"), driver, sink);
    auto &first_net = mesh.net(first, "O", sink, "I1", "first_input");
    mesh.net(first, "O", second, "I0", "first_input");
    const auto first_input = mesh.task(first_net, first, sink, "I1");
    const auto first_fanout = mesh.task(first_net, first, second);
    const auto second_input = mesh.task(mesh.net(second, "O", sink, "I2", "second_input"),
                                        second, sink, "I2");

    const auto trigger_route = mesh.line({source, {2, 3}, new_sink});
    Route old_first_route{mesh.pin(old_driver, output_local, true),
                          mesh.jump(old_driver, old_input_relay, output_local, landing_node, 1, true),
                          mesh.jump(old_input_relay, old_sink, landing_node, first_input_dst, 1)};
    mesh.ground(old_first_route, old_sink, first_input_dst, secondary_local);
    Route first_route{mesh.pin(new_driver, output_local, true),
                      mesh.jump(new_driver, new_sink, output_local, first_input_dst, 1, true)};
    mesh.ground(first_route, new_sink, first_input_dst, secondary_local);
    const auto old_fanout_route = mesh.line({old_driver, {4, 7}, old_fanout});
    const auto new_fanout_route = mesh.line({new_driver, new_fanout}, output_local, input_local, 2);
    const auto old_second_route = mesh.line({old_fanout, old_sink}, output_local, third_local, 3);
    Route new_second_route{mesh.pin(new_fanout, output_local, true),
                           mesh.jump(new_fanout, new_sink, output_local, second_input_dst, 3, true)};
    mesh.ground(new_second_route, new_sink, second_input_dst, third_local);
    mesh.finalize();
    mesh.store(first_input, old_first_route);
    mesh.store(first_fanout, old_fanout_route);
    mesh.store(second_input, old_second_route);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    std::string reason;
    const bool complete = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(complete, reason);
    require(std::ranges::any_of(router.failure_decisions, [](const auto &decision)
    {
        return decision.contains("MOVING_HELD_INPUT_HANDOFF") &&
               decision.contains("held_sink.second_input");
    }), "the nested output did not use the enclosing input's Grounding reservation");
    require(sink.coord == new_sink && first.coord == new_driver && second.coord == new_fanout,
            "the nested move did not reach the three required placements");
    expectPath(mesh.route(trigger), trigger_route);
    expectPath(mesh.route(first_input), first_route);
    expectPath(mesh.route(first_fanout), new_fanout_route);
    expectPath(mesh.route(second_input), new_second_route);
    mesh.audit();
}
// Reconnect a later held input while recursively moving the fanout of the first input's driver.
// Called by case7102().

void case7102()
{
    chooseCompatibleGroundings();
    reconnectReservedInputFromNestedMove();
}
// Verify distinct Grounding assignments and access to a reservation from the owning input's nested reconnect.
// Called by runRoutingEngineRegression() for 7.102_moving_checks_joint_input_grounding.

} // namespace routing_engines
