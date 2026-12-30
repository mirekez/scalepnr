#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteSearchCounts.h"
#include "RouteTaskObserver.h"

#include <filesystem>
#include <iostream>
#include <utility>

namespace routing_engines
{
void case8208()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    using pnr::route_detail::RouteTaskObserver;
    using Clock = scalepnr::ElapsedClock;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(router.moving_trunks_stage && router.moving_input_cells.empty() &&
            trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$12204") &&
            trigger.from_port == "Q" && trigger.from->coord == Coord{24, 79} && trigger.from->pos == 132 &&
            trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$37577") &&
            trigger.to_port == "I4" && trigger.to->coord == Coord{56, 86} && trigger.to->pos == 11 &&
            !router.routeTaskIsComplete(trigger), "expected pending 12204/Q to 37577/I4 before Moving");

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

    require(complete.size() == 21677, "expected all 21,677 prior connections before Moving");
    size_t depth = 0, peak = 0, drivers = 0, sinks = 0;
    const auto observe = [&](const Task &, std::string_view operation, bool entering)
    {
        if (operation != "routeWithDriverMoving" && operation != "moveSinkAndReconnect")
            return;
        if (entering)
        {
            peak = std::max(peak, ++depth);
            if (operation == "routeWithDriverMoving")
                ++drivers;
            else
                ++sinks;
        }
        else
            --depth;
    };
    // Count nested Moving calls, including work discarded when a placement fails.
    // Called by TaskCongestionDiagnostic during case8208().
    const RouteTaskObserver::Callback callback(observe);
    const auto previous = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = previous; });
    startMovingStageTimers(router);
    router.route_stage_deadline = Clock::now() + std::chrono::seconds(4800);
    pnr::RouteDesign::ActiveRouteRequest active(router, trigger, true);
    std::string reason;
    const auto before = pnr::routeSearchCounts();
    const auto start = Clock::now();
    const bool connected = active.finish(router.routeWithDriverMoving(trigger, nullptr, &reason));
    const auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - start);
    const auto after = pnr::routeSearchCounts();
    size_t states = 0;
    for (size_t i = 0; i < after.size(); ++i)
        states += after[i] - before[i];
    std::cout << std::format("12204/Q -> 37577/I4  ms={} states={} driver_calls={} sink_calls={} "
                             "max_depth={} prior_connections={}\n",
                             duration.count(), states, drivers, sinks, peak, complete.size());
    require(connected && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            "Moving failed to connect 12204/Q to 37577/I4. " + reason);
    require(states < 2'000'000, std::format("Moving expanded {} states while closing feedback", states));
    for (auto &task : complete)
    {
        router.canonicalizeRouteTaskSource(task);
        require(router.routeTaskIsComplete(task), std::format("Moving disconnected {}", task.net_name));
    }
}
// Replay the outer driver move and check that recursive feedback preserves every completed connection.
// Called by runRoutingEngineRegression() for 8.208_moving_replays_deep_feedback.
} // namespace routing_engines
