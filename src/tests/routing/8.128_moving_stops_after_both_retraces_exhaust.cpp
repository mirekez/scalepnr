#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"

#include <algorithm>
#include <filesystem>
#include <format>
#include <utility>

namespace routing_engines
{
void case8128()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    using pnr::route_detail::RouteTaskObserver;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$15999") &&
            trigger.from_port == "Q" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$30769") &&
            trigger.to_port == "I3" && !router.routeTaskIsComplete(trigger), "expected 15999/Q to 30769/I3");

    unsigned first_site_calls = 0;
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (task.to != trigger.to)
            return;
        if (entering && operation == "driverMoving" && task.to_port == "I0" && task.to->coord == Coord{24, 80})
            ++first_site_calls;
    };
    // Count attempts to relocate the I0 driver from the rejected sink position.
    // Called at each routing operation by the task observer.
    const RouteTaskObserver::Callback callback(observe);
    const auto old = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = old; });
    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool routed = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(routed) && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            "Moving failed to finish 30769/I3: " + reason);
    require(first_site_calls <= 11, "Moving continued installing drivers with both retraces exhausted");
    const auto inputs = router.movingInputTasks(*trigger.to);
    for (const auto *port : {"I0", "I2", "I4"})
    {
        const auto input = std::ranges::find(inputs, port, &Task::to_port);
        require(input != inputs.end() && router.routeTaskIsComplete(*input),
                std::format("30769/{} is incomplete at ({},{})/{} after {} I0 attempts",
                            port, trigger.to->coord.x, trigger.to->coord.y, trigger.to->pos, first_site_calls));
    }
}
// Return to sink placement when both driver retraces have exhausted their search states.
// Called by runRoutingEngineRegression() for 8.128_moving_stops_after_both_retraces_exhaust.
// The displaced inputs have distinct net bindings that must each remain complete.
} // namespace routing_engines
