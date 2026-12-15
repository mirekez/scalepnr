#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"

#include <algorithm>
#include <filesystem>
#include <optional>
#include <utility>

namespace routing_engines
{
void case8113()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    using pnr::route_detail::RouteTaskObserver;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$13688") &&
                trigger.from_port == "Q" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$37411") &&
                trigger.to_port == "I3" && !router.routeTaskIsComplete(trigger),
            "expected the unfinished Fanout from 13688/Q to 37411/I3");
    const auto driver = std::ranges::find_if(checkpoint.insts, [](auto *cell)
    {
        return cell && cell->makeName(FULL_NAME_LIMIT).ends_with("$31462");
    });
    require(driver != checkpoint.insts.end() && (*driver)->tile.peer, "missing input driver 31462");
    auto *original_tile = (*driver)->tile.peer;
    const auto original_slot = (*driver)->pos;
    std::optional<Task> feedback;
    bool displaced_before_feedback = false;
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (entering && operation == "routeWithDriverMoving" && task.to == trigger.to &&
            task.to_port == "I2" && !feedback)
            displaced_before_feedback = true;
        if (!entering && task.to == trigger.from && task.to_port == "D" && router.routeTaskIsComplete(task))
            feedback = task;
    };
    // Observe the held feedback connection and any premature move of the I2 driver.
    // Called by TaskCongestionDiagnostic on entry to and return from each routing call.
    const RouteTaskObserver::Callback callback(observe);
    const auto old = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = old; });
    startMovingStageTimers(router);
    std::string reason;
    const bool completed = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(completed && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving failed to connect 37411/I3: " + reason);
    require(feedback && router.routeTaskIsComplete(*feedback), "lost the held connection to 13688/D");
    require(!displaced_before_feedback && (*driver)->tile.peer == original_tile && (*driver)->pos == original_slot,
            "a rejected feedback placement displaced 31462");
    const auto inputs = router.movingInputTasks(*trigger.to, trigger.net);
    for (const auto *pin : {"I0", "I1", "I2"})
        require(std::ranges::any_of(inputs, [&](const Task &input)
        {
            return input.to == trigger.to && input.to_port == pin && router.routeTaskIsComplete(input);
        }), "incomplete input after moving 37411/" + std::string(pin));
}
// Reject a site with blocked feedback before Moving displaces the other input drivers.
// Called by runRoutingEngineRegression() for 8.113_moving_reconnects_held_outputs_before_displacing_drivers.
} // namespace routing_engines
