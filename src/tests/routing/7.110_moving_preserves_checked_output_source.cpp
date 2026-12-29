#include "Mesh.h"

namespace routing_engines
{

static void checkMovedOutputSource(bool previously_routed)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver_tile{1, 4}, old{6, 4}, selected{4, 4}, load_tile{8, 7};
    auto &driver = mesh.cell(driver_tile, "driver", {{"O", true}});
    auto &moving = mesh.cell(old, "moving_sink", {{"I0", false}, {"O", true}}, true);
    auto &load = mesh.cell(load_tile, "external_load", {{"I0", false}});
    load.outline.fixed = true;
    mesh.packable(selected);

    // The checked LUT output reaches the load. The adjacent mux has an isolated output LOCAL.
    auto &tile_type = *mesh.tile(selected).tile_type;
    tile_type.elements.front().right_blockers[0] = 1;
    auto &extra = tile_type.elements.emplace_back(Element{.name = "extra", .type = ELEMENT_MUXF7});
    extra.left_blockers[0] = 1;
    tile_type.pin_map.output_nodes[mesh.tile(selected).getNodeNum("MUXF7", "O", 1)].setBit(31);

    auto &trigger_net = mesh.net(driver, "O", moving, "I0", "trigger");
    auto trigger = mesh.task(trigger_net, driver, moving);
    auto &output_net = mesh.net(moving, "O", load, "I0", "external_output");
    const auto output = mesh.task(output_net, moving, load);
    const auto trigger_path = mesh.line({driver_tile, selected});
    const auto original = mesh.line({old, load_tile});
    const auto replacement = mesh.line({selected, load_tile});
    mesh.finalize();
    auto &router = mesh.router;
    if (previously_routed)
        mesh.store(output, original);
    else
    {
        router.route_todo.push_back(output);
        router.route_todo.back().endpoints_prepared = false;
    }
    router.moving_stage = true;
    std::string reason;
    const bool complete = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(complete, reason);
    require(moving.coord == selected && load.coord == load_tile,
            "Moving failed to connect the output to the fixed load");
    auto *load_input = load["I0"];
    const auto *physical_driver = load_input ? load_input->follow() : nullptr;
    require(physical_driver && physical_driver->inst_ref.peer == &moving &&
                router.routeTaskIsComplete(output),
            "Moving lost the checked physical source of the output");
    expectPath(mesh.route(trigger), trigger_path);
    expectPath(mesh.route(output), replacement);
    mesh.audit();
}
// Check that Moving uses the packed LUT output for the fixed external load.
// Called by case7110() for a displaced route and an unstarted connection.

void case7110()
{
    checkMovedOutputSource(true);
    checkMovedOutputSource(false);
}
// Check both ways an output can enter the list of connections for a moved sink.
// Called by runRoutingEngineRegression() for 7.110_moving_preserves_checked_output_source.

}
