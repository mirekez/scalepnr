#include "Mesh.h"
#include "RouteTaskTiming.h"

namespace routing_engines
{

static void checkUnboundOutputAfterMove()
{
    Mesh mesh;
    constexpr int secondary_output = 11;
    const Coord old{2, 5}, selected{3, 5}, first_sink{8, 5}, second_sink{8, 6};
    auto &driver = mesh.cell(old, "driver", {{"O", true}, {"O5", true}}, true);
    auto &load = mesh.cell(first_sink, "first_sink", {{"I0", false}});
    auto &other = mesh.cell(second_sink, "second_sink", {{"I0", false}});
    load.outline.fixed = true;
    other.outline.fixed = true;
    mesh.packable(selected);
    auto &tile = mesh.tile(selected);
    tile.tile_type->pin_map.output_nodes[tile.getNodeNum("LUT6", "O5", 3)].setBit(secondary_output);
    tile.cb_type->local_output_nodes.setBit(secondary_output);
    auto &first = mesh.net(driver, "O", load, "I0", "first");
    auto &second = mesh.net(driver, "O5", other, "I0", "second");
    const auto first_task = mesh.task(first, driver, load);
    const auto second_task = mesh.task(second, driver, other, "I0", "O5");
    const auto first_path = mesh.line({selected, {6, 5}, first_sink});
    const auto second_path = mesh.line({selected, {6, 6}, second_sink},
                                      secondary_output, input_local, 1);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_todo = {first_task, second_task};
    pnr::MovingStageState<Task> moving;
    std::array<pnr::route_detail::RouteStageReport, 6> reports{};
    int low_progress = 0;
    router.performMovingRelocation(moving, low_progress, reports, [](const char *) {});
    require(driver.coord == selected && router.routeTaskIsComplete(first_task),
            "the first trunk did not move the driver to the packable Takeoff");
    require(second.routes.empty() && router.route_todo.size() == 1 &&
                router.route_todo.front().to == &other &&
                router.route_todo.front().from_port == "O5" && !router.route_todo.front().fanout,
            "Moving Trunks dropped or reclassified the unbound trunk of the second output");

    router.performMovingRelocation(moving, low_progress, reports, [](const char *) {});
    require(router.routeTaskIsComplete(second_task) && router.route_todo.empty(),
            "the second output could not take off while the first kept its SRC");
    require(driver.coord == selected && load.coord == first_sink && other.coord == second_sink,
            "routing the second output shifted a placed endpoint");
    expectPath(mesh.route(first_task), first_path);
    expectPath(mesh.route(second_task), second_path);
    mesh.audit();
}

// Preserve an unbound sibling trunk while the first output relocates their driver.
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
    int low_progress = 0;
    router.performMovingRelocation(moving, low_progress, reports, [](const char *) {});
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
    checkUnboundOutputAfterMove();
    checkFixedInputTrunk();
}
// Check the batch preserves independent unbound routes and can finish a fixed input.
// Called by runRoutingEngineRegression() for 8.4_moving_trunks_keep_unbound_output.

} // namespace routing_engines
