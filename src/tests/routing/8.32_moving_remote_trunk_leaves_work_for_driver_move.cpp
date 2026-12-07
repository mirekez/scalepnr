#include "Mesh.h"

namespace routing_engines
{

void case832()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(30, 10);
    constexpr Coord old_driver{4, 4}, first_landing{5, 4};
    constexpr Coord corridor_end{18, 4}, new_driver{24, 4}, sink{24, 5};
    constexpr int first_lane = 80, track_a = 90, track_b = 91;
    auto &driver = mesh.cell(old_driver, "moving_driver", {{"O", true}}, true);
    auto &load = mesh.cell(sink, "held_load", {{"I0", false}});
    load.outline.fixed = true;
    mesh.packable(new_driver);
    auto &net = mesh.net(driver, "O", load, "I0", "remote_trunk");
    auto task = mesh.task(net, driver, load);
    const auto expected = mesh.line({new_driver, sink});

    for (int lane = 0; lane < 9; ++lane)
    {
        const int arrival = first_lane + lane;
        mesh.jump(old_driver, first_landing, output_local, arrival, lane, true);
        mesh.jump(first_landing, {6, 4}, arrival, track_a);
        mesh.jump(first_landing, {6, 4}, arrival, track_b, 1);
    }
    for (int x = 6; x < corridor_end.x; ++x)
        for (int arrival : {track_a, track_b})
        {
            mesh.jump({x, 4}, {x + 1, 4}, arrival, track_a);
            mesh.jump({x, 4}, {x + 1, 4}, arrival, track_b, 1);
        }
    mesh.arc(corridor_end, CB_NODE_DST, track_a, CB_NODE_LOCAL, 181);
    mesh.arc(corridor_end, CB_NODE_DST, track_b, CB_NODE_LOCAL, 182);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    const auto before = work(Engine::moving_destination);
    require(!traceMovingConnection(router, task), "the original driver unexpectedly reached the sink");
    const auto expanded = work(Engine::moving_destination) - before;
    require(expanded > fixed_trace_budget && expanded <= 2 * full_search_states_per_hop + 40,
            "the placed trunk spent " + std::to_string(expanded) + " states before driver relocation");

    std::string reason;
    const bool complete = router.routeWithDriverMoving(task, nullptr, &reason);
    require(complete, reason);
    require(driver.coord == new_driver && load.coord == sink && router.routeTaskIsComplete(task),
            "Moving Trunks did not connect the input from the available driver position");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Bound a remote placed Trunk probe and verify that Backward tracing can relocate its driver.
// Called by runRoutingEngineRegression() for 8.32_moving_remote_trunk_leaves_work_for_driver_move.
// The fixture resolves each physical JUMP along the corridor, so a node mask cannot replace the loops.

} // namespace routing_engines
