#include "Mesh.h"

namespace routing_engines
{

void case831()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord original{6, 4}, sink_tile{4, 4}, upstream{2, 4};
    constexpr int first_pos = 3, second_pos = 11;
    constexpr int first_input = 90, second_input = 91, second_output = 11;
    constexpr int shared_joint = 61, sink_joint = 62, driver_joint = 63;
    constexpr int first_landing = 70, second_landing = 71;

    auto &driver = mesh.cell(original, "driver", {{"I0", false}, {"O", true}}, true);
    auto &input_driver = mesh.cell(upstream, "input_driver", {{"O", true}});
    auto &original_resource = mesh.tile(original);
    original_resource.tile_type->pin_map.input_nodes[
        original_resource.getNodeNum("LUT6", "I0", first_pos)].setBit(first_input);
    mesh.packable(sink_tile);
    auto &resource = mesh.tile(sink_tile);
    auto &type = *resource.tile_type;
    type.elements.push_back({.name = "alternate_logic", .type = ELEMENT_LUT5, .bitmap_pos = 2});
    type.elements.push_back({.name = "alternate_extension", .type = ELEMENT_LUT1, .bitmap_pos = 2});
    type.elements.push_back({.name = "register", .type = ELEMENT_FD});
    type.pin_map.nodes[{"FDRE", "CE", 0}].setBit(input_local);
    type.pin_map.input_nodes[resource.getNodeNum("LUT6", "I0", first_pos)].setBit(first_input);
    type.pin_map.input_nodes[resource.getNodeNum("LUT6", "I0", second_pos)].setBit(second_input);
    type.pin_map.output_nodes[resource.getNodeNum("LUT6", "O", second_pos)].setBit(second_output);
    auto &sink = mesh.cell(sink_tile, "held_sink", {{"CE", false}}, true, "FDRE", 0);
    auto &net = mesh.net(driver, "O", sink, "CE", "held_input");
    auto task = mesh.task(net, driver, sink, "CE");
    auto &input_net = mesh.net(input_driver, "O", driver, "I0", "driver_input");
    auto input_task = mesh.task(input_net, input_driver, driver);

    mesh.jump(upstream, sink_tile, output_local, first_landing, 0, true);
    mesh.arc(sink_tile, CB_NODE_DST, first_landing, CB_NODE_JOINT, shared_joint);
    mesh.arc(sink_tile, CB_NODE_JOINT, shared_joint, CB_NODE_LOCAL, first_input);
    mesh.arc(sink_tile, CB_NODE_LOCAL, output_local, CB_NODE_JOINT, shared_joint);
    mesh.arc(sink_tile, CB_NODE_JOINT, shared_joint, CB_NODE_LOCAL, input_local);
    mesh.arc(sink_tile, CB_NODE_DST, background_dst, CB_NODE_LOCAL, input_local);

    Route expected_input{mesh.jump(upstream, sink_tile, output_local, second_landing, 1, true)};
    mesh.ground(expected_input, sink_tile, second_landing, second_input, driver_joint);
    mesh.arc(sink_tile, CB_NODE_LOCAL, second_output, CB_NODE_JOINT, sink_joint);
    mesh.arc(sink_tile, CB_NODE_JOINT, sink_joint, CB_NODE_LOCAL, input_local);
    mesh.finalize();
    // The packed Crossbar can accept the three distinct drivers this fixture uses.
    resource.packing_input_limit = 3;
    resource.invalidatePlacementCaches();

    pnr::RouteDesign::MovingConnectionFailure parent;
    std::string reason;
    const bool complete = mesh.router.routeWithDriverMoving(
        task, nullptr, &reason, nullptr, nullptr, nullptr, &parent);
    require(complete, reason);
    require(driver.coord == sink_tile && driver.pos == second_pos &&
                sink.coord == sink_tile && sink.pos == 0,
            "Moving did not select the second driver position beside the held sink");
    require(mesh.router.routeTaskIsComplete(input_task) && !parent.task &&
                mesh.router.pending_route_todo.empty(),
            "the move returned before routing the driver's input");
    expectPath(mesh.route(input_task), expected_input);
    const auto &route = mesh.route(task);
    require(route.size() == 4 && route.front().local == second_output &&
                route[1].from_node == second_output && route[1].to_node == sink_joint &&
                route[2].from_node == sink_joint && route[2].to_node == input_local &&
                route.back().local == input_local &&
                !resource.cb.joint_busy.nodes.testBit(shared_joint),
            "the held sink did not use the second position's exact LOCAL path");
    mesh.audit();
}
// Check that a rejected fixed driver retrace leaves the next position eligible.
// Called by runRoutingEngineRegression() for 8.31_moving_tries_next_driver_position_after_retrace_failure.

} // namespace routing_engines
