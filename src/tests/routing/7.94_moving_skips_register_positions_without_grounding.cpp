#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case794()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(12, 12);
    constexpr Coord source{2, 4}, original_sink{5, 5}, candidate{6, 4};
    constexpr int unavailable_local_a = 81, unavailable_local_b = 82;
    constexpr int reachable_local = 83, unrelated_dst = 95;
    auto &old_resource = mesh.tile(original_sink);
    old_resource.tile_type->elements.push_back({.name = "old_register", .type = ELEMENT_FD});
    old_resource.tile_type->pin_map.nodes[{"FDRE", "D", 0}].setBit(input_local);

    auto &resource = mesh.tile(candidate);
    for (uint8_t bit : {0, 1, 2})
        resource.tile_type->elements.push_back({.name = "register", .type = ELEMENT_FD, .bitmap_pos = bit});
    resource.tile_type->pin_map.nodes[{"FDRE", "D", 0}].setBit(unavailable_local_a);
    resource.tile_type->pin_map.nodes[{"FDRE", "D", 4}].setBit(unavailable_local_b);
    resource.tile_type->pin_map.nodes[{"FDRE", "D", 8}].setBit(reachable_local);

    auto &driver = mesh.cell(source, "fixed_driver", {{"O", true}});
    driver.outline.fixed = true;
    auto &sink = mesh.cell(original_sink, "moving_register", {{"D", false}}, true, "FDRE", 0);
    auto &net = mesh.net(driver, "O", sink, "D", "register_input");
    const auto request = mesh.task(net, driver, sink, "D");
    const auto jump = mesh.jump(source, candidate, output_local, landing_node, 0, true);
    mesh.arc(candidate, CB_NODE_DST, unrelated_dst, CB_NODE_LOCAL, unavailable_local_a);
    mesh.arc(candidate, CB_NODE_DST, unrelated_dst, CB_NODE_LOCAL, unavailable_local_b);
    mesh.arc(candidate, CB_NODE_DST, landing_node, CB_NODE_JOINT, 51);
    mesh.arc(candidate, CB_NODE_JOINT, 51, CB_NODE_JOINT, 52);
    mesh.arc(candidate, CB_NODE_JOINT, 52, CB_NODE_JOINT, 53);
    mesh.arc(candidate, CB_NODE_JOINT, 53, CB_NODE_LOCAL, reachable_local);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    std::string reason;
    const bool complete = router.moveSinkAndReconnect(request, nullptr, &request, &reason);
    require(complete, reason);
    require(sink.coord == candidate && sink.pos == 8, "Moving chose a register pin outside the reachable component");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &entry)
    {
        return entry.contains("unreachable_grounding_positions=2 ");
    }), "Moving did not skip both unrelated register positions before packing");
    const Route expected{mesh.pin(source, output_local, true), jump,
                         mesh.pin(candidate, reachable_local, false)};
    expectPath(mesh.route(request), expected);
    mesh.audit();
}
// Check that a reached DST skips unrelated register pins and still uses a reachable typed JOINT chain.
// Called by runRoutingEngineRegression() for 7.94_moving_skips_register_positions_without_grounding.

} // namespace routing_engines
