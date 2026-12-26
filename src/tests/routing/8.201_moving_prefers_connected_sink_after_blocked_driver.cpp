#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"

#include <filesystem>
#include <utility>

namespace routing_engines
{
void case8201()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    using pnr::route_detail::RouteTaskObserver;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    auto *driver = trigger.from;
    auto *sink = trigger.to;
    require(router.moving_trunks_stage && !trigger.fanout && driver && sink &&
            driver->makeName(FULL_NAME_LIMIT).ends_with("$12203") && trigger.from_port == "Q" &&
            driver->coord == Coord{13, 103} && driver->pos == 12 &&
            sink->makeName(FULL_NAME_LIMIT).ends_with("$37575") && trigger.to_port == "I4" &&
            sink->coord == Coord{51, 87} && sink->pos == 11 && !router.routeTaskIsComplete(trigger),
            "expected pending connection 12203/Q to 37575/I4");

    std::vector<Task> complete;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
        {
            if (!binding.from || !binding.to || !binding.owner)
                continue;
            Task task{binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name};
            if (router.routeTaskIsComplete(task))
                complete.push_back(std::move(task));
        }

    size_t sink_passes = 0;
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (!entering || operation != "moveSinkAndReconnect" || !task.to)
            return;
        if (task.to == sink && task.to_port == "I4")
            ++sink_passes;
        require(task.to_port != "I0" || !task.to->makeName(FULL_NAME_LIMIT).ends_with("$30196"),
                "reconnecting the moved driver displaced 30196/I0 before using a reachable sink site");
    };
    // Fail when Moving enters the expensive displacement, even if the driver later rolls back.
    // Called by TaskCongestionDiagnostic during case8201().
    const RouteTaskObserver::Callback callback(observe);
    const auto old = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = old; });
    // Restore the enclosing diagnostic observer after the replay.
    // Called when case8201() exits.
    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest active(router, trigger, true);
    std::string reason;
    const bool moved = active.finish(router.routeWithDriverMoving(trigger, nullptr, &reason));
    require(moved && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            "Moving failed to connect 12203/Q to 37575/I4. " + reason);
    require((sink_passes == 1 || sink_passes == 2) && driver->coord == Coord{13, 103} && driver->pos == 12 &&
            sink->coord != Coord{51, 87}, std::format("expected one or two sink passes to keep driver 12203 in place, passes={} driver=({},{})/{} sink=({},{})/{}",
                sink_passes, driver->coord.x, driver->coord.y, driver->pos, sink->coord.x, sink->coord.y, sink->pos));
    const auto inputs = router.movingInputTasks(*sink);
    require(inputs.size() == 5, "expected five inputs on the relocated sink");
    for (const auto &input : inputs)
        require(router.routeTaskIsComplete(input), "missing sink input " + input.to_port);
    for (auto &task : complete)
    {
        router.canonicalizeRouteTaskSource(task);
        require(router.routeTaskIsComplete(task), "Moving disconnected " + task.net_name);
    }
}
// Keep the driver when every held sink trial routed the trigger before another input failed.
// Called by runRoutingEngineRegression() for 8.201_moving_prefers_connected_sink_after_blocked_driver.
} // namespace routing_engines
