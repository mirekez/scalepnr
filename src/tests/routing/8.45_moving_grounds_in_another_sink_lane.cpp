#include "Mesh.h"

namespace routing_engines
{

void case845()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord endpoint{4, 4};
    mesh.packable(endpoint);
    auto &tile = mesh.tile(endpoint);
    tile.tile_type->elements.push_back({.name = "adjacent_lut", .type = ELEMENT_LUT5, .bitmap_pos = 2});
    tile.tile_type->elements.push_back({.name = "fixed_register", .type = ELEMENT_FD});
    tile.tile_type->pin_map.output_nodes[tile.getNodeNum("FDRE", "Q", 0)].setBit(output_local);
    tile.tile_type->pin_map.nodes[{"LUT6", "I0", 11}].setBit(secondary_local);
    auto &driver = mesh.cell(endpoint, "held_register", {{"Q", true}}, true, "FDRE", 0);
    driver.outline.fixed = true;
    auto &sink = mesh.cell(endpoint, "movable_lut", {{"I0", false}}, true);
    auto &net = mesh.net(driver, "Q", sink, "I0", "next_lane");
    auto task = mesh.task(net, driver, sink, "I0", "Q");

    mesh.arc(endpoint, CB_NODE_LOCAL, output_local, CB_NODE_LOCAL, secondary_local);
    mesh.jump(endpoint, {6, 4}, output_local, landing_node, 1, true);
    mesh.jump({2, 4}, endpoint, landing_node, landing_node, 1);
    mesh.arc(endpoint, CB_NODE_DST, landing_node, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    const auto before = work(Engine::moving_trunk);
    std::string reason;
    const bool routed = mesh.router.routeWithDriverMoving(task, nullptr, &reason);
    require(routed, reason);
    require(driver.coord == endpoint && driver.pos == 0 && sink.coord == endpoint && sink.pos == 11,
            "Moving did not choose the destination lane with local Grounding");
    const auto &route = mesh.route(task);
    require(route.size() == 3 && route[1].from_node_type == CB_NODE_LOCAL &&
            route[1].from_node == output_local && route[1].to_node_type == CB_NODE_LOCAL &&
            route[1].to_node == secondary_local && route[1].from == endpoint && route[1].to == endpoint,
            "the published trunk did not use the alternate lane's exact LOCAL arc");
    require(work(Engine::moving_trunk) == before, "Moving scanned JUMPs before trying the alternate lane");
    mesh.audit();
}
// Route a fixed driver by selecting a sink lane that provides direct local Grounding.
// Called by runRoutingEngineRegression() for 8.45_moving_grounds_in_another_sink_lane.

} // namespace routing_engines
