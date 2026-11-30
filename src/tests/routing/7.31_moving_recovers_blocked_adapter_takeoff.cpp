#include "Mesh.h"

namespace routing_engines
{
namespace
{

void addSourceAdapterSlots(Mesh &mesh, Coord at)
{
    using namespace fpga;
    auto &tile = mesh.tile(at);
    Element lut{.name = "driver", .type = ELEMENT_LUT5, .bitmap_pos = 2};
    Element adapter{.name = "adapter", .type = ELEMENT_MUXF7, .bitmap_pos = 2,
                    .elements_to_left = ELEMENT_MUXF7};
    lut.right_blockers[2] = 1 << 2;
    adapter.left_blockers[2] = 1 << 2;
    tile.tile_type->elements = {lut, adapter};
    tile.tile_type->pin_map.output_nodes[tile.getNodeNum("MUXF7", "O", 9)].setBit(output_local);
}
// Create one LUT position with a dedicated output adapter.
// Called for the old and candidate driver placements by case731().

} // namespace

void case731()
{
    Mesh mesh;
    const Coord old{1, 4}, selected{3, 4}, relay{6, 4}, sink{8, 4};
    addSourceAdapterSlots(mesh, old);
    addSourceAdapterSlots(mesh, selected);
    auto &driver = mesh.cell(old, "driver", {{"O", true}}, true, "LUT6", 11);
    auto &adapter = mesh.cell(old, "adapter", {{"I1", false}, {"O", true}}, false, "MUXF7", 9);
    adapter.tile.clear();
    adapter.pos = -1;
    adapter.cell_ref->attributes["scalepnr_passthrough"] = "source";
    auto &local = mesh.net(driver, "O", adapter, "I1", "local_output");
    local.void_net = true;
    require(mesh.tile(old).tryAddAt(&adapter, 9) == 9, "could not pack the source adapter");

    auto &receiver = mesh.cell(sink, "sink", {{"I0", false}}, true);
    auto &signal = mesh.net(adapter, "O", receiver, "I0", "blocked_adapter");
    auto task = mesh.task(signal, adapter, receiver);
    const auto expected = mesh.line({selected, relay, sink});
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    require(signal.routes.empty(), "the task should have no earlier released binding");
    require(router.routeTaskOrFail(task, "Moving destinations", 80, true, true),
            "the adapter's physical source cluster could not move for a new Takeoff");
    require(driver.coord == selected && adapter.coord == selected && receiver.coord == sink,
            "the source relocation did not move the driver and its adapter together");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Move a generated adapter's physical owner when its output has no usable Takeoff.
// Called by runRoutingEngineRegression() for 7.31_moving_recovers_blocked_adapter_takeoff.

} // namespace routing_engines
