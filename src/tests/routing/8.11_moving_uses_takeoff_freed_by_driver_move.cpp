#include "Mesh.h"

namespace routing_engines
{

void case811()
{
    using namespace fpga;
    Mesh mesh;
    const Coord old{1, 4}, selected{2, 4}, relay{4, 4}, approach{6, 4}, sink{8, 4};
    const Coord other_sink{4, 7};
    constexpr int other_output = 11, old_arrival = 64, other_arrival = 65;
    auto &driver = mesh.cell(old, "driver", {{"O", true}, {"O5", true}}, true);
    auto &receiver = mesh.cell(sink, "sink", {{"I0", false}});
    receiver.outline.fixed = true;
    auto &other_load = mesh.cell(other_sink, "other_load", {{"I0", false}});
    auto &net = mesh.net(driver, "O", receiver, "I0", "trigger");
    auto &old_output = mesh.net(driver, "O5", other_load, "I0", "displaced");
    auto task = mesh.task(net, driver, receiver);
    auto displaced = mesh.task(old_output, driver, other_load, "I0", "O5");
    mesh.packable(selected);
    for (Coord at : {old, selected})
    {
        auto &tile = mesh.tile(at);
        tile.tile_type->pin_map.output_nodes[tile.getNodeNum("LUT6", "O5", 3)].setBit(other_output);
        tile.cb_type->local_output_nodes.setBit(other_output);
    }
    const auto expected = mesh.line({selected, relay, approach, sink});
    Route old_path{mesh.pin(old, other_output, true),
                   mesh.jump(old, selected, other_output, old_arrival, 1, true),
                   mesh.jump(selected, relay, old_arrival, landing_node),
                   mesh.jump(relay, other_sink, landing_node, other_arrival, 1)};
    mesh.ground(old_path, other_sink, other_arrival);
    const auto new_output = mesh.line({selected, {3, 7}, other_sink}, other_output, input_local, 3);
    const auto victim = occupyJump(mesh, expected[3], true);
    mesh.finalize();
    mesh.store(displaced, old_path);

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    std::vector<Task> outputs;
    std::string reason;
    const bool complete = router.moveUnfinishedTrunk(task, &outputs, &reason);
    require(complete, reason);
    require(driver.coord == selected && router.routeTaskIsComplete(task),
            "Moving lost the now-free first jump of the selected trunk");
    expectPath(mesh.route(task), expected);
    if (!router.routeTaskIsComplete(victim.task))
        routeReleasedTransit(mesh, victim.task, victim.bypass, true);
    expectPath(mesh.route(victim.task), victim.bypass);
    require(std::ranges::any_of(outputs, [&](const Task &output)
                { return output.from == &driver && output.from_port == "O5" && output.to == &other_load; }),
            "Moving did not queue the retired output at its new placement");
    require(router.routeNetTask(displaced, 0) && router.routeTaskIsComplete(displaced),
            "the retired output did not reconnect through its new Takeoff");
    expectPath(mesh.route(displaced), new_output);
    mesh.audit();
}
// Keep a proved Takeoff that the driver's relocation frees before the remaining Grounding cut.
// Called by runRoutingEngineRegression() for 8.11_moving_uses_takeoff_freed_by_driver_move.

} // namespace routing_engines
