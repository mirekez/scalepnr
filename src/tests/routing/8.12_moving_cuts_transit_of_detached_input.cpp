#include "Mesh.h"

namespace routing_engines
{

namespace
{

// Move a driver whose old input occupies the selected Takeoff as transit.
// Called by case812() for a direct driver and an adapter in a packed cluster.
void checkDetachedInput(bool use_adapter)
{
    Mesh mesh;
    const Coord old{1, 4}, selected{2, 4}, relay{4, 4}, approach{6, 4}, sink{8, 4};
    const Coord upstream{1, 8}, input_relay{3, 7};
    constexpr int old_arrival = 64, old_landing = 65;
    constexpr int lut_pos = 11, mux_pos = 9, lane = 2;
    if (use_adapter)
    {
        for (const Coord at : {old, selected})
        {
            using namespace fpga;
            auto &tile = mesh.tile(at);
            Element lut{.name = "logic", .type = ELEMENT_LUT5, .bitmap_pos = lane};
            Element mux{.name = "mux", .type = ELEMENT_MUXF7, .bitmap_pos = lane,
                        .elements_to_left = ELEMENT_MUXF7};
            lut.right_blockers[lane] = 1 << lane;
            mux.left_blockers[lane] = 1 << lane;
            tile.tile_type->elements = {lut, mux};
            tile.tile_type->pin_map.nodes[{"LUT6", "I0", lut_pos}].setBit(input_local);
            tile.tile_type->pin_map.output_nodes[tile.getNodeNum("MUXF7", "O", mux_pos)]
                .setBit(output_local);
        }

    }

    auto &driver = mesh.cell(old, "driver", {{"I0", false}, {"O", true}}, true,
                             "LUT6", use_adapter ? lut_pos : 3);
    rtl::Inst *physical_driver = &driver;
    if (use_adapter)
    {
        auto &adapter = mesh.cell(old, "adapter", {{"I1", false}, {"O", true}},
                                  false, "MUXF7", mux_pos);
        adapter.tile.clear();
        adapter.pos = -1;
        adapter.cell_ref->attributes["scalepnr_passthrough"] = "source";
        mesh.net(driver, "O", adapter, "I1", "dedicated");
        require(mesh.tile(old).tryAddAt(&adapter, mux_pos) == mux_pos,
                "could not pack the driver's adapter");
        physical_driver = &adapter;
    }

    auto &receiver = mesh.cell(sink, "sink", {{"I0", false}});
    receiver.outline.fixed = true;
    auto &control = mesh.cell(upstream, "control", {{"O", true}});
    control.outline.fixed = true;
    auto &net = mesh.net(*physical_driver, "O", receiver, "I0", "trigger");
    auto &input_net = mesh.net(control, "O", driver, "I0", "driver_input");
    auto task = mesh.task(net, *physical_driver, receiver);
    const auto input = mesh.task(input_net, control, driver);
    mesh.packable(selected);

    const auto expected = mesh.line({selected, relay, approach, sink});
    Route old_input{mesh.pin(upstream, output_local, true),
                    mesh.jump(upstream, selected, output_local, old_arrival, 1, true),
                    mesh.jump(selected, relay, old_arrival, anchor_node),
                    mesh.jump(relay, old, anchor_node, old_landing, 3)};
    mesh.ground(old_input, old, old_landing);
    Route new_input{old_input[0], old_input[1], mesh.jump(selected, input_relay, old_arrival, anchor_node, 3),
                    mesh.jump(input_relay, selected, anchor_node, anchor_node, 3)};
    mesh.ground(new_input, selected, anchor_node);
    const auto victim = occupyJump(mesh, expected[3], true);
    mesh.finalize();
    mesh.tile(selected).packing_input_limit = 2;
    mesh.store(input, old_input);

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    std::string reason;
    const bool complete = router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(complete, reason);
    require(driver.coord == selected && physical_driver->coord == selected &&
                router.routeTaskIsComplete(input),
            "the move did not replace the detached input's old transit");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(input), new_input);
    if (!router.routeTaskIsComplete(victim.task))
        expectPath(mesh.route(victim.task), victim.bypass);
    expectPath(mesh.route(victim.task), victim.bypass);
    mesh.audit();
}
} // namespace

// Preempt a detached input's transit after its cell moves onto that Crossbar.
// Called by runRoutingEngineRegression() for 8.12_moving_cuts_transit_of_detached_input.
void case812()
{
    checkDetachedInput(false);
    checkDetachedInput(true);
}

} // namespace routing_engines
