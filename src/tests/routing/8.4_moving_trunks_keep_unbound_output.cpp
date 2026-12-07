#include "Mesh.h"
#include "RouteTaskTiming.h"

namespace routing_engines
{

static void checkUnboundOutputAfterMove(bool during_moving_destinations)
{
    Mesh mesh;
    constexpr int secondary_output = 11;
    const Coord old{2, 5}, selected{3, 5}, first_sink{8, 5}, second_sink{8, 6};
    const Coord routed_sink{7, 7}, waiting_sink{8, 7};
    auto &driver = mesh.cell(old, "driver", {{"O", true}, {"O5", true}}, true);
    auto &load = mesh.cell(first_sink, "first_sink", {{"I0", false}});
    auto &other = mesh.cell(second_sink, "second_sink", {{"I0", false}});
    auto &routed = mesh.cell(routed_sink, "routed_sink", {{"I0", false}});
    auto &waiting = mesh.cell(waiting_sink, "waiting_sink", {{"I0", false}});
    load.outline.fixed = true;
    other.outline.fixed = true;
    mesh.packable(selected);
    auto &tile = mesh.tile(selected);
    tile.tile_type->pin_map.output_nodes[tile.getNodeNum("LUT6", "O5", 3)].setBit(secondary_output);
    tile.cb_type->local_output_nodes.setBit(secondary_output);
    auto &first = mesh.net(driver, "O", load, "I0", "first");
    auto &second = mesh.net(driver, "O5", other, "I0", "second");
    mesh.net(driver, "O", routed, "I0", "first");
    mesh.net(driver, "O", waiting, "I0", "first");
    const auto first_task = mesh.task(first, driver, load);
    const auto second_task = mesh.task(second, driver, other, "I0", "O5");
    auto routed_fanout = mesh.task(first, driver, routed);
    auto waiting_fanout = mesh.task(first, driver, waiting);
    routed_fanout.fanout = waiting_fanout.fanout = true;
    const auto first_path = mesh.line({selected, {6, 5}, first_sink});
    const auto second_path = mesh.line({selected, {6, 6}, second_sink},
                                      secondary_output, input_local, 1);
    const auto former_fanout = mesh.line({old, {5, 7}, routed_sink});
    const auto restored_fanout = mesh.line({selected, {6, 5}, routed_sink});
    const auto future_fanout = mesh.line({selected, {6, 5}, waiting_sink});
    mesh.finalize();
    mesh.store(routed_fanout, former_fanout);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.moving_trunks_stage = !during_moving_destinations;
    router.route_progress_stage = during_moving_destinations
        ? pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX
        : pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
    router.route_todo = {first_task, second_task};
    auto &fanouts = during_moving_destinations ? router.route_todo : router.fanout_route_todo;
    fanouts.insert(fanouts.end(), {routed_fanout, waiting_fanout});
    if (during_moving_destinations)
    {
        auto nested_trunk = first_task;
        std::string reason;
        require(router.moveUnfinishedTrunk(nested_trunk, nullptr, &reason), reason);
    }
    else
    {
        pnr::MovingStageState<Task> moving;
        std::array<pnr::route_detail::RouteStageReport, 6> reports{};
        router.routeMovingConnections(moving, reports);
        require(router.route_todo.empty() &&
                    reports[pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX].attempted == 1,
                "the source move left its second output for a separate scheduler attempt");
    }
    require(driver.coord == selected && router.routeTaskIsComplete(first_task),
            "the first trunk did not move the driver to the packable Takeoff");
    require(router.routeTaskIsComplete(second_task) && router.pending_route_todo.empty(),
            "the source move left its second output for a separate scheduler attempt");
    require(driver.coord == selected && load.coord == first_sink && other.coord == second_sink,
            "routing the second output shifted a placed endpoint");
    expectPath(mesh.route(first_task), first_path);
    expectPath(mesh.route(second_task), second_path);
    require(router.routeTaskIsComplete(routed_fanout), "moving the driver lost its routed Fanout");
    expectPath(mesh.route(routed_fanout), restored_fanout);
    require(!router.routeTaskIsComplete(waiting_fanout) &&
                std::ranges::any_of(fanouts, [&](const auto &queued)
                { return queued.to == &waiting; }),
            "moving a driver started an untouched Fanout before its scheduled turn");

    router.moving_stage = router.moving_trunks_stage = false;
    router.fanout_stage = true;
    router.route_progress_stage = pnr::route_detail::FANOUT_STAGE_INDEX;
    router.route_recursion_budget = 80;
    require(router.routeNetTask(waiting_fanout, 0), "Fanouts could not route from the moved driver");
    expectPath(mesh.route(waiting_fanout), future_fanout);
    mesh.audit();
}

// Finish affected routes and active trunks while preserving queued, untouched Fanouts.
// Called by case84() before the fixed I/O control.

static void checkFixedInputTrunk()
{
    Mesh mesh;
    const Coord source{0, 2}, relay{4, 3}, sink{8, 3};
    auto &input = mesh.cell(source, "pad_buffer", {{"O", true}}, false, "IBUF", 0);
    input.outline.fixed = true;
    auto &load = mesh.cell(sink, "load", {{"I0", false}}, true);
    auto &pins = mesh.tile(source).tile_type->pin_map;
    pins.rememberResourcePinName(fpga::TILE_PIN_OUTPUT, 0, "I");
    pins.output_nodes[0].setBit(output_local);
    auto &net = mesh.net(input, "O", load, "I0", "input_trunk");
    const auto task = mesh.task(net, input, load);
    const auto expected = mesh.line({source, relay, sink});
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_todo.push_back(task);
    pnr::MovingStageState<Task> moving;
    std::array<pnr::route_detail::RouteStageReport, 6> reports{};
    router.routeMovingConnections(moving, reports);
    require(router.routeTaskIsComplete(task) && router.route_todo.empty(),
            "Moving Trunks did not finish the fixed I/O connection");
    require(input.coord == source && load.coord == sink, "the wire search moved an endpoint");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Route a fixed I/O driver that arrived in the Moving Trunks queue without a binding.
// Called by case84() to exercise the batch's fixed-position route.

void case84()
{
    checkUnboundOutputAfterMove(false);
    checkUnboundOutputAfterMove(true);
    checkFixedInputTrunk();
}
// Check the batch preserves independent unbound routes and can finish a fixed input.
// Called by runRoutingEngineRegression() for 8.4_moving_trunks_keep_unbound_output.

} // namespace routing_engines
