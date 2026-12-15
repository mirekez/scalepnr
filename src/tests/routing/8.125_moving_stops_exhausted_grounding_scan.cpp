#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"

#include <filesystem>
#include <optional>
#include <utility>

namespace routing_engines
{
void case8125()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    using pnr::route_detail::RouteTaskObserver;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$13606") &&
                trigger.from_port == "Q" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$31367") &&
                trigger.to_port == "I4" && !router.routeTaskIsComplete(trigger),
            "expected the unfinished Moving Trunk from 13606/Q to 31367/I4");

    std::optional<Task> sibling;
    unsigned driver_calls = 0;
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (entering && operation == "driverMoving" && task.to && task.to_port == "D" &&
            task.to->makeName(FULL_NAME_LIMIT).ends_with("$13605") && task.to->coord == Coord{55, 94})
            ++driver_calls;
        if (!entering && task.to == trigger.to && task.to_port == "I2" && router.routeTaskIsComplete(task))
            sibling = task;
    };
    // Count driver attempts at the first position and record the completed sibling connection.
    // Called on entry to and return from each observed routing operation.
    const RouteTaskObserver::Callback callback(observe);
    const auto old = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = old; });
    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool routed = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(routed) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving failed to connect 31367/I4: " + reason);
    require(sibling && sibling->from && sibling->from->makeName(FULL_NAME_LIMIT).ends_with("$13605") &&
            router.routeTaskIsComplete(*sibling), "Moving did not finish 13605/Q to 31367/I2");
    const auto inputs = router.movingInputTasks(*sibling->from);
    const auto data = std::ranges::find(inputs, "D", &Task::to_port);
    require(data != inputs.end() && data->to == sibling->from && router.routeTaskIsComplete(*data),
            "Moving did not finish 13605/D");
    require(driver_calls <= 4, "Moving continued to install positions after exhausting the occupied retrace");
}
// Check the final data route even if the placed search completes it without driverMoving().
// Called by runRoutingEngineRegression() for 8.125_moving_stops_exhausted_grounding_scan.
} // namespace routing_engines
