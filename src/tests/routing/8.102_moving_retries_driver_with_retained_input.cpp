#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"

#include <array>
#include <filesystem>
#include <optional>
#include <utility>

namespace routing_engines
{
void case8102()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    using pnr::route_detail::RouteTaskObserver;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$14203") && trigger.from_port == "Q" &&
                trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28606") && trigger.to_port == "I4",
            "expected the captured move of 14203/Q to 28606/I4");

    bool saw_prefix = false, tried_driver_move = false;
    std::array<std::optional<Task>, 5> inputs;
    std::optional<Task> output;
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (entering && task.to == trigger.to && task.to_port == "I0")
        {
            tried_driver_move |= operation == "routeWithDriverMoving";
            if (operation == "routeNetTask")
            {
                const auto *route = pnr::findBoundRoute(task.net, task.from, task.to, task.from_port, task.to_port,
                                                        task.net_name);
                saw_prefix |= route && !route->empty() && !router.routeTaskIsComplete(task) &&
                              !router.sourceTreeHasCompleteExit(*task.from, task.from_port);
            }
        }
        if (entering || !router.routeTaskIsComplete(task))
            return;
        if (task.to == trigger.to && task.to_port.size() == 2 && task.to_port[0] == 'I' &&
            task.to_port[1] >= '0' && task.to_port[1] <= '4')
            inputs[task.to_port[1] - '0'] = task;
        if (task.from == trigger.to && task.to_port == "I0" && task.to->makeName(FULL_NAME_LIMIT).ends_with("$28621"))
            output = task;
    };
    // Observe the retained prefix at placed routing entry and the bindings that must survive the move.
    // Called by TaskCongestionDiagnostic on entry to and return from routing calls.
    const RouteTaskObserver::Callback callback(observe);
    const auto old = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = old; });
    startMovingStageTimers(router);
    std::string reason;
    const bool completed = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(completed && !router.routeStageSearchCancelled(), "Moving failed to reconnect 28606: " + reason);
    require(saw_prefix, "the placed input search must see a prefix without a completed sibling");
    require(!tried_driver_move, "a placement can reconnect I0 while keeping its driver held");
    for (const auto &input : inputs)
        require(input && router.routeTaskIsComplete(*input), "28606 lost a routed input");
    auto &driver = *inputs[0]->from;
    require(driver.makeName(FULL_NAME_LIMIT).ends_with("$28591") && driver.coord == Coord{55, 87} &&
                driver.pos == 135, "Moving displaced 28591 despite a route from its original slot");
    require(output && router.routeTaskIsComplete(*output), "28606 lost its output to 28621/I0");
}
// Reconnect a moved sink when its input driver has a surviving prefix and no complete exit.
// Called by runRoutingEngineRegression() for 8.102_moving_retries_driver_with_retained_input.
// Each of the five input bindings needs a separate live completion check.
} // namespace routing_engines
