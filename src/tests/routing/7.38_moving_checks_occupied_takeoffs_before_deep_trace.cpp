#include "Mesh.h"

#include <array>

namespace routing_engines
{
namespace
{

Transit holdTakeoff(Mesh &mesh, const Wire &jump, int row)
{
    const Coord origin{0, row}, approach{1, row}, relay{6, row}, sink{8, row};
    auto &driver = mesh.cell(origin, "transit_driver_" + std::to_string(row), {{"O", true}});
    auto &load = mesh.cell(sink, "transit_sink_" + std::to_string(row), {{"I0", false}});
    auto &net = mesh.net(driver, "O", load, "I0", "transit_" + std::to_string(row));
    const auto task = mesh.task(net, driver, load);
    const int departure = 70 + row;
    Route original{mesh.pin(origin, output_local, true),
                   mesh.jump(origin, approach, output_local, 70, 7, true),
                   mesh.jump(approach, jump.from, 70, departure, 7),
                   mesh.jump(jump.from, jump.to, departure, jump.dst, jump.jump & 15),
                   mesh.jump(jump.to, relay, jump.dst, 72, 7),
                   mesh.jump(relay, sink, 72, 73, 7)};
    mesh.ground(original, sink, 73);
    Route bypass{original[0], original[1], original[2],
                 mesh.jump(jump.from, relay, departure, 72, 8),
                 original[5], original[6], original[7]};
    return {task, original, bypass, mesh.store(task, original)};
}
// Occupy the request's exact Takeoff and leave its transit owner a Repair bypass.
// Called by case738() for the two independent Takeoffs.

} // namespace

void case738()
{
    Mesh mesh;
    constexpr Coord source{0, 4}, wrong{3, 4}, right{3, 3}, sink{9, 4};
    auto task = connection(mesh, source, sink);
    task.from->outline.fixed = task.to->outline.fixed = true;
    const auto expected = mesh.line({source, right, {7, 3}, sink});
    const auto first = mesh.jump(source, wrong, output_local, landing_node, 0, true);
    const auto wrong_owner = holdTakeoff(mesh, first, 0);
    const auto right_owner = holdTakeoff(mesh, expected[1], 9);

    constexpr std::array corridor{
        Coord{3, 5}, Coord{4, 5}, Coord{5, 5}, Coord{6, 5}, Coord{7, 5},
        Coord{7, 6}, Coord{6, 6}, Coord{5, 6}, Coord{4, 6}, Coord{3, 6},
        Coord{2, 6}, Coord{1, 6}, Coord{1, 7}, Coord{2, 7}, Coord{3, 7},
        Coord{4, 7}, Coord{5, 7}, Coord{6, 7},
    };
    constexpr int alternate_landing = 33;
    mesh.jump(wrong, corridor.front(), landing_node);
    mesh.jump(wrong, corridor.front(), landing_node, alternate_landing, 1);
    for (size_t index = 1; index < corridor.size(); ++index)
        for (int dst : {landing_node, alternate_landing})
        {
            mesh.jump(corridor[index - 1], corridor[index], dst);
            mesh.jump(corridor[index - 1], corridor[index], dst, alternate_landing, 1);
        }
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    const auto before = work(Engine::moving_destination);
    pnr::RouteDesign::BlockingRouteRepair repair(router, task, true);
    const bool complete = pnr::route_detail::traceMovingConnection(router, task, true);
    const auto expanded = work(Engine::moving_destination) - before;
    require(repair.finish(complete), "the first occupied Takeoff hid the later legal Takeoff after " +
                                     std::to_string(expanded) + " states");
    require(expanded < 512, "the short Takeoff check spent more work than the fixture needs");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(wrong_owner.task), wrong_owner.original);
    expectPath(mesh.route(right_owner.task), right_owner.bypass);
    require(router.route_stats.preempt_success == 1 && router.repair_restart_todo.empty(),
            "only the proved Takeoff's owner should require Repair");
    mesh.audit();
}
// Check later occupied Takeoffs before exploring a large disconnected suffix.
// Called by runRoutingEngineRegression() for 7.38_moving_checks_occupied_takeoffs_before_deep_trace.
// Each corridor Tile has two physical jumps to produce more states than Moving's shared allowance.

} // namespace routing_engines
