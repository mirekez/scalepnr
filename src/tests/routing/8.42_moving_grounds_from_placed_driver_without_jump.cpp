#include "Mesh.h"

namespace routing_engines
{

void case842()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord endpoint{4, 4}, transit{4, 6};
    auto &driver = mesh.cell(endpoint, "driver", {{"O", true}}, true);
    auto &resource = mesh.tile(endpoint);
    resource.tile_type->elements.push_back({.name = "register", .type = ELEMENT_FD});
    resource.tile_type->pin_map.nodes[{"FDRE", "CE", 0}].setBit(input_local);
    auto &sink = mesh.cell(endpoint, "sink", {{"CE", false}}, false, "FDRE", 0);
    auto &net = mesh.net(driver, "O", sink, "CE", "local_trunk");
    auto task = mesh.task(net, driver, sink, "CE");

    mesh.arc(endpoint, CB_NODE_LOCAL, output_local, CB_NODE_LOCAL, input_local);
    mesh.line({endpoint, transit, endpoint});
    mesh.finalize();

    const auto before = work(Engine::moving_trunk);
    std::string reason;
    require(mesh.router.routeWithDriverMoving(task, nullptr, &reason), reason);
    const auto &route = mesh.route(task);
    require(driver.coord == endpoint && sink.coord == endpoint && sink.pos == 0,
            "Moving changed a placement that already had a local connection");
    require(route.size() == 3 && route[1].type == Wire::WIRE_ROUTE_EDGE &&
            route[1].from == endpoint && route[1].to == endpoint &&
            route[1].from_node_type == CB_NODE_LOCAL && route[1].from_node == output_local &&
            route[1].to_node_type == CB_NODE_LOCAL && route[1].to_node == input_local,
            "Moving preferred a JUMP detour to the direct packed LOCAL path");
    require(work(Engine::moving_trunk) == before, "the local route entered the reverse JUMP scan");
    mesh.audit();
}
// Check that a placed driver grounds a packed input directly before Moving searches for JUMPs.
// Called by runRoutingEngineRegression() for 8.42_moving_grounds_from_placed_driver_without_jump.

} // namespace routing_engines
