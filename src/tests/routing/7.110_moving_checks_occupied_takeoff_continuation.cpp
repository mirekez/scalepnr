#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{
void case7110OccupiedTakeoff()
{
    Mesh mesh;
    constexpr Coord driver{3, 4}, relay{5, 4}, blocked{7, 4}, selected{5, 6}, old{9, 4};
    constexpr Coord source{0, 1}, before{1, 2}, after{7, 2}, end{9, 1};
    auto &output = mesh.cell(driver, "output", {{"O", true}});
    auto &sink = mesh.cell(old, "moving_sink", {{"I0", false}}, true);
    auto &signal = mesh.net(output, "O", sink, "I0", "signal");
    auto trigger = mesh.task(signal, output, sink);
    auto owner = connection(mesh, source, end);
    mesh.packable(blocked);
    mesh.packable(selected);

    const auto takeoff = mesh.jump(driver, relay, output_local, anchor_node, 0, true);
    const auto conflict = mesh.jump(relay, blocked, anchor_node, 74);
    Route rejected{takeoff, conflict};
    mesh.ground(rejected, blocked, 74);
    Route expected{mesh.pin(driver, output_local, true), takeoff, mesh.jump(relay, selected, anchor_node)};
    mesh.ground(expected, selected, anchor_node);

    Route original{mesh.pin(source, output_local, true),
                   mesh.jump(source, before, output_local, 70, 7, true),
                   mesh.jump(before, driver, 70, 71, 7),
                   mesh.jump(driver, relay, 71, anchor_node),
                   mesh.jump(relay, after, anchor_node, 72, 7),
                   mesh.jump(after, end, 72, 73, 7)};
    mesh.ground(original, end, 73);
    Route bypass(original.begin(), original.begin() + 3);
    bypass.push_back(mesh.jump(driver, relay, 71, 75, 2));
    bypass.push_back(mesh.jump(relay, blocked, 75, 74));
    bypass.push_back(mesh.jump(blocked, after, 74, 72, 8));
    bypass.insert(bypass.end(), original.end() - 3, original.end());
    mesh.finalize();
    mesh.store(owner, original);
    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = router.fanout_preemption_enabled = true;
    std::string reason;
    const bool finished = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(finished && sink.coord == selected, "failed to reconnect at the alternate site: " + reason);
    require(std::ranges::none_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("TAKEOFF_CANDIDATE_REJECT");
    }), "Moving tried packing a sink beyond an exit required by the displaced route");
    expectPath(mesh.route(trigger), expected);
    expectPath(mesh.route(owner), bypass);
    require(router.route_stats.preempt_success == 1 && router.pending_route_todo.empty(),
            "Moving must replace the incumbent and complete in the same call");
    mesh.audit();
}
// Exercise a contested Takeoff with one exit required by the displaced route.
// Called by runRoutingEngineRegression() for 7.110_moving_checks_occupied_takeoff_continuation.
} // namespace routing_engines
