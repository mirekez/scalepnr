#include "Mesh.h"

namespace routing_engines
{

void case834()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(30, 10);
    constexpr Coord old_driver{3, 4}, retained{4, 4}, first_landing{5, 4};
    constexpr Coord corridor_end{18, 4}, new_driver{24, 4}, sink{24, 5};
    constexpr int first_lane = 80, track_a = 90, track_b = 91;
    auto &driver = mesh.cell(old_driver, "moving_driver", {{"O", true}}, true);
    auto &load = mesh.cell(sink, "held_load", {{"I0", false}});
    load.outline.fixed = true;
    mesh.packable(new_driver);
    auto &net = mesh.net(driver, "O", load, "I0", "remote_nested_input");
    const auto task = mesh.task(net, driver, load);
    Route prefix{mesh.pin(old_driver, output_local, true),
                 mesh.jump(old_driver, retained, output_local, landing_node, 1, true)};
    const auto expected = mesh.line({new_driver, sink});

    for (int lane = 0; lane < 9; ++lane)
    {
        const int arrival = first_lane + lane;
        mesh.jump(retained, first_landing, landing_node, arrival, lane);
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
    mesh.store(task, prefix);
    // A retained prefix owns the last landing while its next hop is unresolved.
    mesh.tile(retained).cb.dst_busy.nodes.setBit(landing_node);

    auto &router = mesh.router;
    require(!router.routeTaskIsComplete(task) && !router.sourceTreeHasCompleteExit(driver, "O"),
            "the setup needs a partial route with no complete sibling");
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    const auto before = work(Engine::moving_destination);
    std::string reason;
    std::vector<Task> inputs{task};
    const bool complete = router.moveInputSources(inputs, &reason);
    const auto expanded = work(Engine::moving_destination) - before;
    require(complete, reason);
    require(expanded > fixed_trace_budget && expanded <= initial_moving_placement_states + 40,
            "the remote nested input spent " + std::to_string(expanded) + " placed states");
    require(driver.coord == new_driver && load.coord == sink && router.routeTaskIsComplete(task),
            "Moving Trunks did not reconnect the input with the sink held");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Bound the placed trace from a retained partial route and finish the held input by relocating its driver.
// Called by runRoutingEngineRegression() for 8.34_moving_bounds_remote_nested_input_probe.

} // namespace routing_engines
