#include "Mesh.h"

#include <array>

namespace routing_engines
{

static void checkOutputProbeBeforeSinkRelocation(bool admitted, bool preemption)
{
    Mesh mesh;
    constexpr Coord trigger_source{0, 3}, driver_old{9, 3}, driver_new{4, 3};
    constexpr Coord sink_old{9, 8}, sink_new{4, 2};
    auto &source = mesh.cell(trigger_source, "trigger_source", {{"O", true}});
    auto &driver = mesh.cell(driver_old, "moved_driver", {{"I0", false}, {"O", true}}, true);
    auto &sink = mesh.cell(sink_old, "output_sink", {{"I0", false}}, true);
    source.outline.fixed = true;
    sink.outline.fixed = admitted;
    sink.pnr_completed = admitted;
    mesh.packable(driver_new);
    mesh.packable(sink_new);

    auto &request = mesh.net(source, "O", driver, "I0", "trigger");
    auto &output = mesh.net(driver, "O", sink, "I0", "output");
    const auto trigger_task = mesh.task(request, source, driver);
    const auto output_task = mesh.task(output, driver, sink);
    const auto trigger_path = mesh.line({trigger_source, {2, 3}, driver_new});
    const auto output_path = mesh.line({driver_new, sink_new});
    mesh.store(output_task, mesh.line({driver_old, {9, 6}, sink_old}));

    constexpr std::array corridor{
        Coord{5, 3}, Coord{6, 3}, Coord{7, 3}, Coord{8, 3}, Coord{8, 4},
        Coord{7, 4}, Coord{6, 4}, Coord{5, 4}, Coord{5, 5}, Coord{6, 5},
        Coord{7, 5}, Coord{8, 5}, Coord{8, 6}, Coord{7, 6}, Coord{6, 6},
        Coord{5, 6}, Coord{5, 7}, Coord{6, 7}, Coord{7, 7},
    };
    constexpr int alternate_landing = 33;
    mesh.jump(driver_new, corridor.front(), output_local, landing_node, 0, true);
    mesh.jump(driver_new, corridor.front(), output_local, alternate_landing, 1, true);
    for (size_t index = 1; index < corridor.size(); ++index)
        for (int entry : {landing_node, alternate_landing})
        {
            mesh.jump(corridor[index - 1], corridor[index], entry, landing_node, 0);
            mesh.jump(corridor[index - 1], corridor[index], entry, alternate_landing, 1);
        }
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_preemption_enabled = preemption;
    const auto before = work(Engine::moving_destination);
    std::string reason;
    const bool completed = router.moveSinkAndReconnect(trigger_task, nullptr, &trigger_task, &reason);
    require(completed, reason);
    const auto expanded = work(Engine::moving_destination) - before;
    require(expanded <= 32784, "the old output placement consumed " +
            std::to_string(expanded) + " states before the movable sink could relocate");
    require(driver.coord == driver_new && sink.coord == sink_new,
            "the output relocation did not keep the restored driver placement");
    require(sink.pnr_reopened == admitted && !sink.pnr_completed,
            "the output relocation did not reopen the earlier sink admission");
    expectPath(mesh.route(trigger_task), trigger_path);
    expectPath(mesh.route(output_task), output_path);
    mesh.audit();
}
// Check that a cut output can relocate an admitted or new sink after a bounded placed probe.
// Called by case719().
// The corridor needs separate jumps at each Tile and each landing DST to branch in the router.

static void checkOutputIntoProtectedDriver(bool connected)
{
    Mesh mesh;
    constexpr Coord source{0, 0}, fork{1, 1}, alternate{0, 2};
    constexpr Coord protected_at{9, 9}, load_at{9, 8};
    auto &driver = mesh.cell(source, "moved_output_driver", {{"O", true}});
    auto &protected_driver = mesh.cell(protected_at, "protected_driver",
        {{"I0", false}, {"O", true}}, true);
    auto &load = mesh.cell(load_at, "completed_load", {{"I0", false}});
    auto &enclosing_signal = mesh.net(protected_driver, "O", load, "I0", "completed_output");
    auto &incident_signal = mesh.net(driver, "O", protected_driver, "I0", "incident_output");
    const auto enclosing_task = mesh.task(enclosing_signal, protected_driver, load);
    const auto incident_task = mesh.task(incident_signal, driver, protected_driver);
    const auto enclosing_path = mesh.line({protected_at, load_at});
    Route incident_path;
    if (connected)
        incident_path = mesh.line({source, fork, alternate, protected_at});
    else
    {
        mesh.jump(source, fork, output_local, landing_node, 0, true);
        mesh.jump({9, 7}, protected_at, output_local, landing_node, 0, true);
        mesh.arc(protected_at, fpga::CB_NODE_DST, landing_node, fpga::CB_NODE_LOCAL, input_local);
    }
    mesh.store(enclosing_task, enclosing_path);

    // The ordinary placed trace spends its limit under the first landing.
    constexpr std::array corridor{
        Coord{2, 2}, Coord{3, 3}, Coord{4, 4}, Coord{5, 5}, Coord{6, 6},
        Coord{7, 7}, Coord{8, 8}, Coord{8, 7}, Coord{7, 8}, Coord{8, 6}, Coord{7, 6},
        Coord{6, 7}, Coord{5, 7}, Coord{5, 8}, Coord{6, 8}, Coord{6, 9}, Coord{7, 9},
        Coord{8, 9},
    };
    constexpr int second_dst = 33;
    for (int entry : {landing_node, second_dst})
        mesh.jump(fork, corridor.front(), landing_node, entry, entry == second_dst ? 1 : 0);
    const size_t corridor_size = connected ? 11 : corridor.size();
    for (size_t index = 1; index < corridor_size; ++index)
        for (int entry : {landing_node, second_dst})
        {
            mesh.jump(corridor[index - 1], corridor[index], entry, landing_node);
            mesh.jump(corridor[index - 1], corridor[index], entry, second_dst, 1);
        }
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    pnr::RouteDesign::ActiveRouteRequest enclosing(router, enclosing_task, true);
    std::vector<pnr::RouteDesign::RouteTask> outputs{incident_task};
    std::string reason;
    pnr::RouteDesign::MovingConnectionFailure failure;
    const auto forward_before = work(Engine::trace_forward);
    const auto moving_before = work(Engine::moving_destination);
    const bool complete = router.rerouteMovedOutputs(outputs, &reason, failure);
    const auto forward_expanded = work(Engine::trace_forward) - forward_before;
    const auto moving_expanded = work(Engine::moving_destination) - moving_before;
    require(complete == connected, "unexpected result routing the protected output: " + reason);
    require(forward_expanded + moving_expanded > 0 &&
                forward_expanded <= pnr::route_detail::fixed_trace_budget &&
                moving_expanded <= 32768 && !router.routeStageSearchCancelled(),
            "the protected output spent " + std::to_string(forward_expanded) + " Forward and " +
                std::to_string(moving_expanded) + " Moving states or cancelled the stage");
    require(protected_driver.coord == protected_at && driver.coord == source,
            "output repair changed a protected endpoint placement");
    expectPath(mesh.route(enclosing_task), enclosing_path);
    if (connected)
        expectPath(mesh.route(incident_task), incident_path);
    mesh.audit();
}
// Reconnect an output into the driver protected by an enclosing repair.
// Called by case719() with a free detour and with a disconnected branching corridor.

void case719()
{
    checkOutputProbeBeforeSinkRelocation(false, false);
    checkOutputProbeBeforeSinkRelocation(true, false);
    checkOutputProbeBeforeSinkRelocation(false, true);
    checkOutputProbeBeforeSinkRelocation(true, true);
    checkOutputIntoProtectedDriver(true);
    checkOutputIntoProtectedDriver(false);
}
// Exercise movable and protected sinks during displaced output routing.
// Called by runRoutingEngineRegression() for 7.19_moving_bounds_output_probe_before_relocation.

} // namespace routing_engines
