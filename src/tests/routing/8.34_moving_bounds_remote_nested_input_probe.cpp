#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{

static void checkDisconnectedPlacedDriver(pnr::route_detail::MovingForwardProbe probe,
                                          bool remote_local_decoy = false,
                                          bool continue_prefix = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(remote_local_decoy ? 28 : 10, 10);
    constexpr Coord old_driver{1, 8}, branch{2, 8}, new_driver{9, 2}, sink{9, 1};
    constexpr int first_lane = 80, second_lane = 81;
    auto task = connection(mesh, old_driver, sink);
    mesh.packable(new_driver);
    constexpr std::array corridor{branch, Coord{3, 8}, Coord{4, 8}, Coord{5, 8}, Coord{6, 8},
        Coord{7, 8}, Coord{8, 8}, Coord{8, 7}, Coord{7, 7}, Coord{6, 7}, Coord{5, 7},
        Coord{4, 7}, Coord{3, 7}, Coord{3, 6}, Coord{4, 6}, Coord{5, 6}, Coord{6, 6}};
    Route prefix{mesh.pin(old_driver, output_local, true),
                 mesh.jump(old_driver, branch, output_local, first_lane, 0, true)};
    mesh.jump(old_driver, branch, output_local, second_lane, 1, true);
    for (size_t index = 1; index < corridor.size(); ++index)
        for (int arrival : {first_lane, second_lane})
        {
            mesh.jump(corridor[index - 1], corridor[index], arrival, first_lane);
            mesh.jump(corridor[index - 1], corridor[index], arrival, second_lane, 1);
        }
    const auto expected = mesh.line({new_driver, sink});
    if (remote_local_decoy)
    {
        constexpr Coord remote{25, 2};
        constexpr int relay = 130;
        CBType::ResolvedLocal link{};
        link.delta = sink - remote;
        link.target_node_type = CB_NODE_LOCAL;
        link.target_cb_type_id = mesh.tile(sink).cb_type->type_id;
        link.target_nodes.setBit(input_local);
        mesh.tile(remote).cb_type->local_by_local[relay].push_back(link);
        for (int joint = 100; joint < 2300; ++joint)
            mesh.arc(remote, CB_NODE_JOINT, joint, CB_NODE_LOCAL, relay);
    }
    mesh.finalize();
    mesh.store(task, prefix);
    mesh.tile(branch).cb.dst_busy.nodes.setBit(first_lane);
    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(task.to);
    const auto forward_work = [] { return work(Engine::moving_destination) + work(Engine::trace_forward); };
    // Count both routes that a moved input can take through the Forward search.
    // Called before and after the placed attempt.
    const auto before = forward_work();
    const bool routed = continue_prefix ? runIsolatedMovingTrace(router, task.net_name, [&]
    {
        return router.reconnectPlacedConnection(task, probe);
    }) : tracePlacedMovingFixture(router, task, false, probe);
    require(!routed, "the old driver reached the moved input");
    const auto states = forward_work() - before;
    require(states < 100, "the moved input retraced a disconnected placed driver for " +
                          std::to_string(states) + " states");
    std::string reason;
    require(router.routeWithDriverMoving(task, nullptr, &reason), reason);
    require(task.from->coord == new_driver && task.to->coord == sink,
            "Moving did not keep the sink in place and relocate the driver");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Check a moved input whose old driver can approach the sink through many disconnected paths.
// Called by case834() through both placed retry paths before driver relocation.

static void checkConnectedPlacedPrefix()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord driver{1, 4}, branch{3, 4}, relay{5, 4}, sink{7, 4};
    auto task = connection(mesh, driver, sink);
    const auto expected = mesh.line({driver, branch, relay, sink});
    mesh.finalize();
    mesh.store(task, {expected[0], expected[1]});
    mesh.tile(branch).cb.dst_busy.nodes.setBit(expected[1].dst);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(task.to);
    const bool connected = runIsolatedMovingTrace(router, task.net_name, [&]
    {
        return router.reconnectPlacedConnection(task, MovingForwardProbe::before_endpoint_relocation);
    });
    require(connected, "the placed check prevented a valid continuation");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Keep the ordinary retained continuation when the moved sink can reach its branch.
// Called by case834() after checking the disconnected placed paths.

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
    const bool complete = runIsolatedMovingTrace(router, task.net_name, [&]
    {
        return router.moveInputSources(inputs, &reason);
    });
    const auto expanded = work(Engine::moving_destination) - before;
    require(complete, reason);
    require(expanded > fixed_trace_budget && expanded <= initial_moving_placement_states + 40,
            "the remote nested input spent " + std::to_string(expanded) + " placed states");
    require(driver.coord == new_driver && load.coord == sink && router.routeTaskIsComplete(task),
            "Moving Trunks did not reconnect the input with the sink held");
    expectPath(mesh.route(task), expected);
    mesh.audit();
    checkDisconnectedPlacedDriver(MovingForwardProbe::before_endpoint_relocation);
    checkDisconnectedPlacedDriver(MovingForwardProbe::after_placed_driver_probe);
    checkDisconnectedPlacedDriver(MovingForwardProbe::before_endpoint_relocation, true);
    checkDisconnectedPlacedDriver(MovingForwardProbe::before_endpoint_relocation, false, true);
    checkConnectedPlacedPrefix();
}
// Bound or skip the placed probe before reconnecting a held input by relocating its driver.
// Called by runRoutingEngineRegression() for 8.34_moving_bounds_remote_nested_input_probe.

} // namespace routing_engines
