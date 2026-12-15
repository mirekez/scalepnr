#include "Mesh.h"

namespace routing_engines
{

void case7111()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver_tile{3, 4}, sink_tile{6, 4}, load_tile{8, 4};
    mesh.packable(driver_tile);

    // The held driver's LUT can reach the input. The adjacent MUX output has no Takeoff.
    auto &tile_type = *mesh.tile(driver_tile).tile_type;
    tile_type.elements.front().right_blockers[0] = 1;
    auto &mux = tile_type.elements.emplace_back(Element{.name = "neighbor", .type = ELEMENT_MUXF7});
    mux.left_blockers[0] = 1;
    tile_type.pin_map.output_nodes[mesh.tile(driver_tile).getNodeNum("MUXF7", "O", 1)].setBit(31);

    auto &driver = mesh.cell(driver_tile, "held_driver", {{"O", true}}, true);
    auto &sink = mesh.cell(sink_tile, "moved_sink", {{"I0", false}, {"O", true}});
    auto &load = mesh.cell(load_tile, "load", {{"I0", false}});

    auto &input_net = mesh.net(driver, "O", sink, "I0", "held_input");
    auto &output_net = mesh.net(sink, "O", load, "I0", "trigger");
    auto input = mesh.task(input_net, driver, sink);
    input.endpoints_prepared = false;
    const auto trigger = mesh.task(output_net, sink, load);
    const auto expected = mesh.line({driver_tile, sink_tile});
    const auto trigger_path = mesh.line({sink_tile, load_tile});
    mesh.finalize();
    mesh.store(trigger, trigger_path);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(&driver);
    router.moving_input_cells.insert(&sink);
    pnr::RouteDesign::ActiveRouteRequest enclosing(router, trigger, true);
    std::vector inputs{input};
    std::string reason;
    const bool complete = router.moveInputSources(inputs, &reason);
    require(complete && enclosing.finish(complete), reason);
    const auto *physical_driver = sink["I0"]->follow();
    require(physical_driver && physical_driver->inst_ref.peer == &driver &&
                router.routeTaskIsComplete(input) && router.routeTaskIsComplete(trigger),
            "Moving retargeted the held driver's Takeoff");
    require(driver.coord == driver_tile && sink.coord == sink_tile,
            "Reconnecting the input moved a held endpoint");
    expectPath(mesh.route(input), expected);
    expectPath(mesh.route(trigger), trigger_path);
    mesh.audit();
}
// Keep the physical Takeoff when nested Moving reconstructs a held driver's input task.
// Called by runRoutingEngineRegression() for 7.111_moving_input_preserves_held_takeoff.

}
