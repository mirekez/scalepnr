#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"

#include <filesystem>
#include <utility>

namespace routing_engines
{
// Preserve the site with both inputs connected when Preemption can reroute the displaced input.
// Called by runRoutingEngineRegression() for 8.192_moving_prefers_sites_with_connected_inputs.
void case8192()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    using pnr::route_detail::RouteTaskObserver;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$15895") &&
            trigger.from_port == "Q" && trigger.from->coord == Coord{14, 110} &&
            trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28817") &&
            trigger.to_port == "I3" && trigger.to->coord == Coord{52, 96} && !router.routeTaskIsComplete(trigger),
            "expected pending connection 15895/Q to 28817/I3");

    // Read a complete connection incident on the displaced sink from the checkpoint.
    // Called by case8192() before Moving.
    const auto captured_route = [&](size_t net_index, size_t binding_index)
    {
        auto &net = checkpoint.module->nets.at(net_index);
        const auto &binding = net.routes.at(binding_index);
        return Task{binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name};
    };
    const auto data = captured_route(385, 17);
    const auto displaced = captured_route(4467, 0);
    const auto output = captured_route(1094, 0);
    auto *sink = displaced.to;
    require(sink && sink->makeName(FULL_NAME_LIMIT).ends_with("$28988") && sink->coord == Coord{52, 96} && sink->pos == 135 &&
            displaced.to_port == "I1" && data.to == sink && data.to_port == "I0" && output.from == sink &&
            router.routeTaskIsComplete(data) && router.routeTaskIsComplete(displaced) && router.routeTaskIsComplete(output),
            "expected both inputs and the output of 28988 to be routed before preemption");

    size_t driver_moves = 0;
    // Count recursive requests to move the driver of 28988/I0 independently of CPU speed.
    // Called by TaskCongestionDiagnostic during case8192().
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (entering && operation == "routeWithDriverMoving" && task.net_name == data.net_name)
            ++driver_moves;
    };
    const RouteTaskObserver::Callback callback(observe);
    const auto old = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = old; });
    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest active(router, trigger, true);
    const bool connected = active.finish(router.routeTaskOrFail(trigger, "Basic routing", false, false, true));
    require(connected && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            "Moving did not finish 15895/Q to 28817/I3");
    require(router.routeTaskIsComplete(data), "28988/I0 lost its driver");
    require(router.routeTaskIsComplete(displaced), "28988/I1 lost its driver");
    require(router.routeTaskIsComplete(output), "28988 lost its output");
    require(sink->coord == Coord{52, 96} && sink->pos == 135,
            "28988 moved despite a complete route to its original site");
    require(driver_moves == 0, "the preferred search retried a site that needed the input driver to move");
}
} // namespace routing_engines
