#include "Mesh.h"

namespace routing_engines
{

void case854()
{
    Mesh mesh(10, 10);
    constexpr Coord old_driver{1, 8}, placed_driver{5, 4}, sink{5, 5};
    auto task = connection(mesh, old_driver, sink);
    task.to->outline.fixed = true;
    mesh.packable(placed_driver);
    const auto expected = mesh.line({placed_driver, sink});
    const auto incumbent = occupyJump(mesh, expected[1]);

    constexpr int lanes = 8;
    constexpr int detour_dst = 80;
    constexpr int earlier_dst = 27;
    constexpr Coord other_source{8, 8}, other_departure{9, 5}, other_sink{8, 6};
    const auto earlier = connection(mesh, other_source, other_sink);
    Route earlier_path{mesh.pin(other_source, output_local, true),
                       mesh.jump(other_source, other_departure, output_local, 71, 6, true),
                       mesh.jump(other_departure, sink, 71, earlier_dst, 6),
                       mesh.jump(sink, other_sink, earlier_dst, 72, 6)};
    mesh.ground(earlier_path, other_sink, 72);
    mesh.arc(sink, fpga::CB_NODE_DST, earlier_dst, fpga::CB_NODE_LOCAL, input_local);
    mesh.store(earlier, earlier_path);

    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(placed_driver, {6, 4}, output_local, detour_dst + lane, lane, true);
        for (int x = 6; x < 9; ++x)
            for (int previous = 0; previous < lanes; ++previous)
                mesh.jump({x, 4}, {x + 1, 4}, detour_dst + previous, detour_dst + lane, lane);
        mesh.jump({9, 4}, {9, 5}, detour_dst + lane, detour_dst);
    }
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    const auto before = work(Engine::forward_join);
    std::string reason;
    require(router.routeWithDriverMoving(task, nullptr, &reason), reason);
    const auto spent = work(Engine::forward_join) - before;
    require(spent == 0, "the mapped driver spent " + std::to_string(spent) + " Forward join states");
    require(task.from->coord == placed_driver && task.to->coord == sink,
            "Moving did not use the directly connected driver and held sink");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(incumbent.task), incumbent.bypass);
    expectPath(mesh.route(earlier), earlier_path);
    require(router.route_stats.preempt_success == 1 && router.pending_route_todo.empty(),
            "the original owner was not reconnected within the same request");
    mesh.audit();
}
// Exercise the direct, occupied JUMP to a held sink after publishing the driver's placement.
// Called by runRoutingEngineRegression() for 8.54_moving_checks_direct_occupied_grounding_takeoff.

} // namespace routing_engines
