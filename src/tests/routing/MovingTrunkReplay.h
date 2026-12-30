#pragma once

#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteSearchCounts.h"
#include "RouteTaskObserver.h"

#include <filesystem>
#include <iostream>
#include <utility>

namespace routing_engines
{
inline size_t replayMovingTrunk(moving_checkpoint::MovingCheckpoint &checkpoint,
                                std::string_view connection, size_t prior_connections)
{
    using pnr::route_detail::RouteTaskObserver;
    using Clock = scalepnr::ElapsedClock;
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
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

    require(complete.size() == prior_connections,
            std::format("Expected {} earlier connections, loaded {}", prior_connections, complete.size()));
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
    // Called by TaskCongestionDiagnostic during replayMovingTrunk().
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
    std::cout << std::format("{}  ms={} states={} driver_calls={} sink_calls={} "
                             "max_depth={} prior_connections={}\n",
                             connection, duration.count(), states, drivers, sinks, peak, complete.size());
    require(connected && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            std::format("Moving failed to connect {}. {}", connection, reason));
    for (auto &task : complete)
    {
        router.canonicalizeRouteTaskSource(task);
        require(router.routeTaskIsComplete(task), std::format("Moving disconnected {}", task.net_name));
    }
    return states;
}
// Run one outer Moving Trunks request and verify all previously completed connections.
// Called by case8208() and case8209().
} // namespace routing_engines
