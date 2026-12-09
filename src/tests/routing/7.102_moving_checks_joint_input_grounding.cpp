#include "Mesh.h"
#include "RouteMoving.h"

namespace routing_engines
{

void case7102()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{0, 3}, branch{2, 3}, rejected{4, 3}, selected{5, 3}, old{9, 3};
    constexpr Coord first_source{0, 5}, second_source{0, 7};
    constexpr int shared_dst = 74, alternate_dst = 75, third_local = 22;

    auto &driver = mesh.cell(source, "trigger", {{"O", true}});
    auto &first = mesh.cell(first_source, "first_input", {{"O", true}});
    auto &second = mesh.cell(second_source, "second_input", {{"O", true}});
    auto &sink = mesh.cell(old, "sink", {{"I0", false}, {"I1", false}, {"I2", false}}, true);
    auto task = mesh.task(mesh.net(driver, "O", sink, "I0", "trigger_net"), driver, sink);
    auto first_task = mesh.task(mesh.net(first, "O", sink, "I1", "first_net"), first, sink, "I1");
    auto second_task = mesh.task(mesh.net(second, "O", sink, "I2", "second_net"), second, sink, "I2");

    for (const Coord candidate : {rejected, selected})
    {
        mesh.packable(candidate);
        mesh.tile(candidate).tile_type->pin_map.nodes[{"LUT6", "I2", 3}].setBit(third_local);
        mesh.arc(candidate, CB_NODE_DST, shared_dst, CB_NODE_LOCAL, secondary_local);
        mesh.arc(candidate, CB_NODE_DST, shared_dst, CB_NODE_LOCAL, third_local);
    }
    mesh.tile(old).tile_type->pin_map.nodes[{"LUT6", "I2", 3}].setBit(third_local);

    mesh.jump(branch, rejected, landing_node);
    mesh.arc(rejected, CB_NODE_DST, landing_node, CB_NODE_LOCAL, input_local);
    mesh.jump(first_source, rejected, output_local, shared_dst, 0, true);
    mesh.jump(second_source, rejected, output_local, shared_dst, 0, true);

    const auto trigger_route = mesh.line({source, branch, selected});
    Route first_route{mesh.pin(first_source, output_local, true),
                      mesh.jump(first_source, selected, output_local, alternate_dst, 0, true)};
    mesh.ground(first_route, selected, alternate_dst, secondary_local);
    Route second_route{mesh.pin(second_source, output_local, true),
                       mesh.jump(second_source, selected, output_local, shared_dst, 0, true)};
    mesh.ground(second_route, selected, shared_dst, third_local);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    std::string reason;
    require(router.moveUnfinishedCell(task, nullptr, &task, &reason), reason);
    require(sink.coord == selected, "Moving did not select the jointly groundable position");
    const auto bad_placement = pnr::movingPlacementKey(rejected.x, rejected.y, 3);
    for (const auto &[cell, positions] : router.move_tried_placements)
        require(std::ranges::find(positions, bad_placement) == positions.end(),
                "Moving selected a position whose two inputs could only use the same DST");
    expectPath(mesh.route(task), trigger_route);
    expectPath(mesh.route(first_task), first_route);
    expectPath(mesh.route(second_task), second_route);
    mesh.audit();
}
// Reject a packed sink whose two remaining inputs compete for one arrival.
// Called by runRoutingEngineRegression() for 7.102_moving_checks_joint_input_grounding.

} // namespace routing_engines
