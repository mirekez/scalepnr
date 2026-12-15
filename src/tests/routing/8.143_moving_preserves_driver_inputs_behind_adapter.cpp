#include "Mesh.h"
#include "MovingLimits.h"

#include <format>

namespace routing_engines
{

void case8143()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver_site{2, 4}, driver_spare{4, 3};
    constexpr Coord sink_site{6, 4}, sink_spare{4, 5};
    constexpr Coord upstream_a{1, 3}, upstream_b{1, 5};
    constexpr int lut_slot = 11, mux_slot = 9, element_lane = 2;
    constexpr int first_arrival = 41, second_arrival = 42;
    for (const Coord at : {driver_site, driver_spare})
    {
        auto &tile = mesh.tile(at);
        Element lut{.name = "driver", .type = ELEMENT_LUT5, .bitmap_pos = element_lane};
        Element adapter{.name = "adapter", .type = ELEMENT_MUXF7, .bitmap_pos = element_lane,
                        .elements_to_left = ELEMENT_MUXF7};
        lut.right_blockers[element_lane] = 1 << element_lane;
        adapter.left_blockers[element_lane] = 1 << element_lane;
        tile.tile_type->elements = {lut, adapter};
        tile.tile_type->pin_map.nodes[{"LUT6", "I0", lut_slot}].setBit(input_local);
        tile.tile_type->pin_map.nodes[{"LUT6", "I1", lut_slot}].setBit(secondary_local);
        tile.tile_type->pin_map.output_nodes[tile.getNodeNum("MUXF7", "O", mux_slot)]
            .setBit(output_local);
    }

    auto &driver = mesh.cell(driver_site, "driver", {{"I0", false}, {"I1", false}, {"O", true}},
                             false, "LUT6", lut_slot);
    driver.cnt_inputs = 2;
    driver.tile.clear();
    driver.pos = -1;
    require(mesh.tile(driver_site).tryAddAt(&driver, lut_slot, false) == lut_slot,
            "could not pack driver owner");
    auto &adapter = mesh.cell(driver_site, "adapter", {{"I1", false}, {"O", true}},
                              false, "MUXF7", mux_slot);
    adapter.tile.clear();
    adapter.pos = -1;
    adapter.cell_ref->attributes["scalepnr_passthrough"] = "source";
    auto &dedicated = mesh.net(driver, "O", adapter, "I1", "dedicated");
    dedicated.void_net = true;
    require(mesh.tile(driver_site).tryAddAt(&adapter, mux_slot) == mux_slot,
            "could not pack the generated output");

    auto &left = mesh.cell(upstream_a, "upstream_a", {{"O", true}});
    auto &right = mesh.cell(upstream_b, "upstream_b", {{"O", true}});
    auto &sink = mesh.cell(sink_site, "sink", {{"I0", false}}, true);
    mesh.packable(sink_spare);
    auto &left_net = mesh.net(left, "O", driver, "I0", "left_input");
    auto &right_net = mesh.net(right, "O", driver, "I1", "right_input");
    auto &trunk_net = mesh.net(adapter, "O", sink, "I0", "affected_trunk");
    auto trunk = mesh.task(trunk_net, adapter, sink);
    const auto first = mesh.task(left_net, left, driver, "I0");
    const auto second = mesh.task(right_net, right, driver, "I1");
    const auto input_path = [&](Coord source, Coord target, int arrival, int pin, int lane)
    {
        Route path{mesh.pin(source, output_local, true),
                   mesh.jump(source, target, output_local, arrival, lane, true)};
        mesh.ground(path, target, arrival, pin);
        return path;
    };
    // Install one input JUMP and its exact Grounding.
    // Called for each routed input and for the same input at the spare driver placement.
    const auto first_path = input_path(upstream_a, driver_site, first_arrival, input_local, 1);
    const auto second_path = input_path(upstream_b, driver_site, second_arrival, secondary_local, 2);
    input_path(upstream_a, driver_spare, first_arrival, input_local, 3);
    input_path(upstream_b, driver_spare, second_arrival, secondary_local, 4);
    const auto keep_driver = mesh.line({driver_site, sink_spare});
    mesh.line({driver_spare, sink_site});
    mesh.finalize();
    mesh.tile(driver_spare).packing_input_limit = 4;
    mesh.store(first, first_path);
    mesh.store(second, second_path);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
    startMovingStageTimers(router);
    std::string reason;
    const bool complete = router.routeWithDriverMoving(trunk, nullptr, &reason);
    require(complete && router.routeTaskIsComplete(trunk) && !router.routeStageSearchCancelled(),
            "Moving did not complete the trunk. " + reason);
    require(driver.coord == driver_site && driver.pos == lut_slot &&
            adapter.coord == driver_site && adapter.pos == mux_slot && sink.coord == sink_spare,
            std::format("Moving chose driver ({},{}) and sink ({},{}) despite the free sink move",
                        driver.coord.x, driver.coord.y, sink.coord.x, sink.coord.y));
    require(router.routeTaskIsComplete(first) && router.routeTaskIsComplete(second),
            "Moving disconnected an existing driver input");
    expectPath(mesh.route(first), first_path);
    expectPath(mesh.route(second), second_path);
    expectPath(mesh.route(trunk), keep_driver);
    mesh.audit();
}
// Check that a nearby trunk preserves the routed inputs of its generated adapter's placement owner.
// Called by runRoutingEngineRegression() for 8.143_moving_preserves_driver_inputs_behind_adapter.

} // namespace routing_engines
