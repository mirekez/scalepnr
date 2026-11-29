#include "Mesh.h"
#include "RouteTaskTiming.h"

namespace routing_engines
{

// Complete two Generic trunks from distinct ports after the first moves their driver.
// Called by runRoutingEngineRegression() for 8.4_moving_trunks_keep_unbound_output.
void case84()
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

} // namespace routing_engines
