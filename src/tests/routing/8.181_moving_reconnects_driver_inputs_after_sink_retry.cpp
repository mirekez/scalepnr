#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"

#include <algorithm>
#include <filesystem>
#include <iostream>
#include <utility>
#include <vector>

namespace routing_engines
{
void case8181()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    using pnr::route_detail::RouteTaskObserver;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    auto *sink = trigger.to;
    require(!router.moving_trunks_stage && trigger.fanout && trigger.from && sink &&
            trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$31322") && trigger.from_port == "O" &&
            sink->makeName(FULL_NAME_LIMIT).ends_with("$31325") && trigger.to_port == "I5" &&
            trigger.from->coord == Coord{24, 77} && sink->coord == Coord{33, 83} &&
            !router.routeTaskIsComplete(trigger), "expected pending fanout 31322/O to 31325/I5");

    const auto inputs = router.movingInputTasks(*sink);
    const auto existing = std::ranges::find(inputs, "I0", &Task::to_port);
    require(existing != inputs.end() && existing->from && router.routeTaskIsComplete(*existing),
            "expected the existing input on 31325/I0");
    auto *driver = existing->from;
    require(driver->makeName(FULL_NAME_LIMIT).ends_with("$31317") && driver->coord == Coord{52, 83},
            "expected 31317 at (52,83)");
    const auto upstream = router.movingInputTasks(*driver);
    const auto data = std::ranges::find(upstream, "I1", &Task::to_port);
    require(upstream.size() == 5 && data != upstream.end() && data->from &&
            data->from->makeName(FULL_NAME_LIMIT).ends_with("$12603") && data->from_port == "Q" &&
            data->from->coord == Coord{52, 90}, "expected five inputs on 31317 including 12603/Q");

    std::vector<Task> branches;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
            if ((binding.from == sink && binding.from_port == "O") ||
                (binding.from == data->from && binding.from_port == "Q"))
                branches.push_back({binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name});
    require(std::ranges::count(branches, sink, &Task::from) == 2 && branches.size() == 11,
            "expected two branches of 31325/O and nine of 12603/Q");
    const auto check_routes = [&]
    {
        const auto check = [&](Task task)
        {
            router.canonicalizeRouteTaskSource(task);
            require(router.routeTaskIsComplete(task), "incomplete route to " +
                    task.to->makeName(FULL_NAME_LIMIT) + "/" + task.to_port);
        };
        // Follow a source that Moving may have repacked behind a passthrough.
        // Called by check_routes() for each original route.
        check(*existing);
        for (const auto &input : upstream)
            check(input);
        for (const auto &branch : branches)
            check(branch);
    };
    // Check the input driver and the branches affected by moving either endpoint.
    // Called by case8181() before and after Moving.
    // Each connection has a separate binding and route owner.
    check_routes();

    auto previous = std::pair{sink->coord, driver->coord};
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        const auto position = std::pair{sink->coord, driver->coord};
        const bool reconnect = entering && operation == "routeWithDriverMoving" &&
                               task.to == driver && task.to_port == "I1";
        if (position == previous && !reconnect)
            return;
        previous = position;
        std::cerr << "8.181 31325 at (" << sink->coord.x << ',' << sink->coord.y << "), 31317 at ("
                  << driver->coord.x << ',' << driver->coord.y << ')'
                  << (reconnect ? " reconnecting 31317/I1" : "") << '\n';
    };
    // Record the placement sequence without requiring a fixed router to repeat rejected sites.
    // Called by TaskCongestionDiagnostic at routing call boundaries during case8181().
    const RouteTaskObserver::Callback callback(observe);
    const auto old = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = old; });
    startMovingStageTimers(router);
    std::string reason;
    const bool connected = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(connected && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            "Moving did not finish 31322/O to 31325/I5. " + reason);
    check_routes();
}
// Reconnect the fanout and preserve the input driver's routes across sink placement retries.
// Called by runRoutingEngineRegression() for 8.181_moving_reconnects_driver_inputs_after_sink_retry.
} // namespace routing_engines
