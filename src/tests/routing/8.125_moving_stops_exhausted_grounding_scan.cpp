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

    std::optional<Task> data, sibling;
    unsigned driver_calls = 0;
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (entering && operation == "driverMoving" && task.to && task.to_port == "D" &&
            task.to->makeName(FULL_NAME_LIMIT).ends_with("$13605"))
        {
            if (task.to->coord == Coord{55, 94})
                ++driver_calls;
            data = task;
        }
        if (!entering && task.to == trigger.to && task.to_port == "I2" && router.routeTaskIsComplete(task))
            sibling = task;
    };
    // Count driver attempts at the first position and keep the two affected connections for inspection.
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
    require(data && sibling && data->to == sibling->from &&
            router.routeTaskIsComplete(*data) && router.routeTaskIsComplete(*sibling),
            "Moving did not finish 13605/D and 31367/I2");
    require(driver_calls <= 4, "Moving continued to install positions after exhausting the occupied retrace");
}
// Finish the captured feedback connections without repeatedly installing drivers at an exhausted Grounding.
// Called by runRoutingEngineRegression() for 8.125_moving_stops_exhausted_grounding_scan.
} // namespace routing_engines
