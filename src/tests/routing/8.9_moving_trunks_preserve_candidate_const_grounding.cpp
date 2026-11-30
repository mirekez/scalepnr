#include "Mesh.h"

namespace routing_engines
{

void case89()
{
    using namespace fpga;
    Mesh mesh;
    const Coord old{2, 2}, target{5, 4}, relay{6, 4};
    constexpr int root = 100, required = 101, ordinary_input = 102;
    constexpr int alternate_pos = 11, alternate_input = 103, alternate_joint = 104;
    constexpr int decoy = 33, typed_entry = 34, first = 35, last = 36;
    auto &driver = mesh.cell(old, "moving_driver", {{"I1", false}, {"O", true}}, true);
    auto &sink = mesh.cell(target, "fixed_sink", {{"I0", false}}, false, "LUT6", 15);
    sink.outline.fixed = true;
    auto &data = mesh.net(driver, "O", sink, "I0", "data");
    auto task = mesh.task(data, driver, sink);

    auto &constant = mesh.cell(old, "constant_one", {{"O", true}});
    constant.cell_ref->module_ref.set(mesh.module);
    auto &vcc = mesh.net(constant, "O", driver, "I1", "one");
    vcc.distributed_source = vcc.distributed_one = vcc.route_protected = true;
    auto load = mesh.task(vcc, constant, driver, "I1");
    auto &literal = constant.conns.front();
    literal.port_ref->is_global = true;
    literal.port_ref->designator = driver.conns.front().port_ref->designator = -2;
    mesh.tech.design.VCC = &rtl::Conn::fromBase(literal);
    for (Coord at : {old, target})
    {
        auto &tile = mesh.tile(at);
        tile.cb_type->constant_one_nodes.setBit(root);
        tile.tile_type->pin_map.input_nodes[tile.getNodeNum("LUT6", "I1", 3)].setBit(secondary_local);
        mesh.arc(at, CB_NODE_LOCAL, root, CB_NODE_JOINT, required);
        mesh.arc(at, CB_NODE_JOINT, required, CB_NODE_LOCAL, secondary_local);
    }

    mesh.packable(target);
    auto &target_tile = mesh.tile(target);
    target_tile.tile_type->elements.push_back({.name = "alternate_logic", .type = ELEMENT_LUT5, .bitmap_pos = 2});
    target_tile.tile_type->elements.push_back({.name = "alternate_extension", .type = ELEMENT_LUT1, .bitmap_pos = 2});
    target_tile.tile_type->pin_map.input_nodes[target_tile.getNodeNum("LUT6", "I0", sink.pos)].setBit(input_local);
    target_tile.tile_type->pin_map.input_nodes[target_tile.getNodeNum("LUT6", "I1", alternate_pos)].setBit(alternate_input);
    target_tile.tile_type->pin_map.output_nodes[target_tile.getNodeNum("LUT6", "O", alternate_pos)].setBit(output_local);
    mesh.arc(target, CB_NODE_LOCAL, root, CB_NODE_JOINT, alternate_joint);
    mesh.arc(target, CB_NODE_JOINT, alternate_joint, CB_NODE_LOCAL, alternate_input);
    mesh.jump({5, 5}, target, ordinary_input, decoy, 0, true);
    mesh.arc(target, CB_NODE_DST, decoy, CB_NODE_LOCAL, input_local);
    const auto takeoff = mesh.jump(target, relay, output_local, typed_entry, 1, true);
    const auto landing = mesh.jump(relay, target, typed_entry, typed_entry, 1);
    mesh.arc(target, CB_NODE_DST, typed_entry, CB_NODE_JOINT, first);
    mesh.arc(target, CB_NODE_JOINT, first, CB_NODE_JOINT, required);
    mesh.arc(target, CB_NODE_JOINT, required, CB_NODE_JOINT, last);
    mesh.arc(target, CB_NODE_JOINT, last, CB_NODE_LOCAL, input_local);
    mesh.finalize();
    require(mesh.router.routeDistributedLocalTask(load), "could not route the original Const input");

    std::string reason;
    const bool complete = mesh.router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(complete, reason);
    require(driver.coord == target && driver.pos == alternate_pos && sink.coord == target,
            "Moving selected a candidate whose Const input is blocked by its own Grounding");
    expectPath(mesh.route(task), {takeoff, landing, mesh.pin(target, input_local, false)});
    require(mesh.router.routeTaskIsComplete(load) &&
                mesh.route(load).front().from == target &&
                mesh.route(load).front().to_node == alternate_joint &&
                mesh.router.constant_repair_todo.empty(),
            "Moving did not reconnect the driver's Const input at the accepted placement");
    mesh.audit();
}
// Move a driver only when the selected Grounding leaves its Const input reachable.
// Called by runRoutingEngineRegression() for 8.9_moving_trunks_preserve_candidate_const_grounding.
// The old and candidate Tiles need separate local constant topology and pin mappings.

} // namespace routing_engines
