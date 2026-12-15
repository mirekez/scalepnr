#include "Mesh.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"
#include "on_return.h"

#include <utility>

namespace routing_engines
{
static void checkSinkPlacementPasses(bool placed_output)
{
    using pnr::route_detail::RouteTaskObserver;
    Mesh mesh;
    constexpr Coord source_tile{0, 3}, original{9, 3}, first{3, 3}, second{6, 3};
    constexpr Coord old_child{9, 6}, new_child{3, 5};
    auto &source = mesh.cell(source_tile, "source", {{"O", true}}, true);
    auto &sink = mesh.cell(original, "sink", {{"I0", false}, {"O", true}}, true);
    auto &child = mesh.cell(old_child, "child", {{"I0", false}}, true);
    source.outline.fixed = true;
    mesh.packable(first);
    mesh.packable(second);
    mesh.packable(new_child);

    auto &trigger_net = mesh.net(source, "O", sink, "I0", "trigger");
    auto &output_net = mesh.net(sink, "O", child, "I0", "output");
    auto trigger = mesh.task(trigger_net, source, sink);
    auto output = mesh.task(output_net, sink, child);
    mesh.line({source_tile, first, second});
    mesh.line({source_tile, first});
    mesh.line({first, new_child}, output_local, input_local, 1);
    mesh.line({second, placed_output ? old_child : Coord{8, 7}}, output_local, input_local, 1);
    mesh.store(output, mesh.line({original, old_child}));
    mesh.finalize();

    std::vector<Coord> fixed_probes, child_moves;
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (!entering || task.net != &output_net)
            return;
        if (operation == "routeNetTask")
            fixed_probes.push_back(sink.coord);
        if (operation == "moveSinkAndReconnect")
            child_moves.push_back(sink.coord);
    };
    // Record where the incident output is attempted and where its sink may move.
    // Called by TaskCongestionDiagnostic on entry to the corresponding route operation.
    const RouteTaskObserver::Callback callback(observe);
    const auto previous = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = previous; });

    auto &router = mesh.router;
    router.moving_stage = true;
    startMovingStageTimers(router);
    std::string reason;
    const bool complete = router.moveUnfinishedDestination(trigger, nullptr, &reason, false);
    require(complete && !router.routeStageSearchCancelled(), reason);
    require(!fixed_probes.empty() && fixed_probes.front() == first &&
                std::ranges::find(fixed_probes, second) != fixed_probes.end(),
            "the held output must be attempted at both parent sites");
    if (placed_output)
        require(sink.coord == second && child.coord == old_child && child_moves.empty(),
                "a later position can route to the existing downstream sink");
    else
        require(sink.coord == first && child.coord == new_child && child_moves == std::vector{first},
                "the second trace must revisit the first site to move its downstream sink");
    require(router.routeTaskIsComplete(trigger) && router.routeTaskIsComplete(output),
            "both the trigger and the output must be complete");
    mesh.audit();
}
// Check both outcomes of the sink placement trace with an incident output.
// Called by case7112() with and without a fixed route from the later site.
// Each position exposes its own Takeoff and is observed before any downstream placement changes.

void case7112()
{
    checkSinkPlacementPasses(true);
    checkSinkPlacementPasses(false);
}
// Check the order of the held and recursive sink placement passes.
// Called by runRoutingEngineRegression() for 7.112_moving_sink_restarts_placement_search.
} // namespace routing_engines
