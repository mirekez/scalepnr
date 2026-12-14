#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"

#include <array>
#include <filesystem>
#include <optional>
#include <utility>

namespace routing_engines
{
void case899()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    using pnr::route_detail::RouteTaskObserver;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$13686") && trigger.from_port == "Q" &&
                trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$37407") && trigger.to_port == "I3" &&
                trigger.to->coord == Coord{51, 93},
            "expected the move of 37407/I3 driven by 13686/Q");

    std::array<std::optional<Task>, 4> inputs;
    inputs[3] = trigger;
    std::optional<Task> feedback;
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (entering && operation == "routeNetTask" && task.to == trigger.from && task.to_port == "D")
            require(task.from == trigger.to && task.from_port == "O" && task.endpoints_prepared,
                    "Moving lost the checked output before reconnecting 13686/D");
        if (entering || !router.routeTaskIsComplete(task))
            return;
        if (task.to == trigger.to && task.to_port.size() == 2 && task.to_port[0] == 'I' &&
            task.to_port[1] >= '0' && task.to_port[1] <= '3')
            inputs[task.to_port[1] - '0'] = task;
        if (task.to == trigger.from && task.to_port == "D")
            feedback = task;
    };
    // Observe the physical feedback driver and the input bindings completed in this move.
    // Called by TaskCongestionDiagnostic at each recursive routing call boundary.
    const RouteTaskObserver::Callback callback(observe);
    const auto old = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = old; });
    startMovingStageTimers(router);
    std::string reason;
    const bool completed = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(completed && !router.routeStageSearchCancelled(), "Moving failed to reconnect 37407: " + reason);
    require(feedback && feedback->from == trigger.to && feedback->from_port == "O" &&
                router.routeTaskIsComplete(*feedback), "37407/O must still drive 13686/D after the move");
    for (const auto &input : inputs)
        require(input && router.routeTaskIsComplete(*input), "37407 lost an input while closing feedback");
}
// Verify the checked output survives the merge of incident tasks and reconnects the held register.
// Called by runRoutingEngineRegression() for 8.99_moving_preserves_checked_feedback_source.
} // namespace routing_engines
