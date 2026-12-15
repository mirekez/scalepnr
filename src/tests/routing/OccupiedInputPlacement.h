#pragma once

#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"
#include "TraceRouteCommon.h"

#include <array>
#include <filesystem>
#include <format>
#include <optional>
#include <utility>
#include <vector>

namespace routing_engines
{
inline void checkOccupiedPlacement(bool preserve_tree)
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).parent_path() /
                    "8.94_moving_skips_exhausted_occupied_placements.jsonl.gz");
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28547") && trigger.to_port == "I1" &&
                trigger.to->coord == Coord{56, 89},
            "the checkpoint must start before Moving reconnects 28547/I1");

    std::vector<Task> siblings;
    for (auto &net : checkpoint.module->nets)
        for (size_t index = 0; index < net.routes.size(); ++index)
        {
            const auto &binding = net.routes[index];
            if (!binding.from || binding.from_port != "Q" || !binding.to || binding.to == trigger.to ||
                !binding.from->makeName(FULL_NAME_LIMIT).ends_with("$14195"))
                continue;
            Task sibling{.from = binding.from, .to = binding.to, .net = &net,
                         .from_port = binding.from_port, .to_port = binding.to_port,
                         .net_name = binding.route_name};
            if (!router.routeTaskIsComplete(sibling))
                continue;
            // Keep the original driver relocation case with fewer surviving branches.
            if (!preserve_tree && siblings.size() >= 5)
                require(fpga::unrouteNetRoute(net, index), "could not reduce the I2 tree");
            else
                siblings.push_back(std::move(sibling));
        }
    require(siblings.size() == (preserve_tree ? 8 : 5), "wrong initial I2 tree size");
    const auto slot = siblings.front().from->pos;
    std::array<std::optional<Task>, 5> inputs;
    inputs[1] = trigger;
    bool tried_held_input = false;
    bool rejected_first_site = false;
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (task.to != trigger.to || task.to_port.size() != 2 || task.to_port[0] != 'I' ||
            task.to_port[1] < '0' || task.to_port[1] > '4')
            return;
        if (entering && operation == "driverMoving" && task.to_port == "I2" &&
            task.to->coord == Coord{52, 80} && task.to->pos == 143)
            tried_held_input = true;
        if (!entering && operation == "routeFanoutTask" && task.to_port == "I2" &&
            task.to->coord == Coord{52, 80} && task.to->pos == 143 && !router.routeTaskIsComplete(task))
            rejected_first_site = true;
        if (!entering && router.routeTaskIsComplete(task))
            inputs[task.to_port[1] - '0'] = task;
    };
    // Remember the held input search and the live connections to each input of the moved cell.
    // Called by TaskCongestionDiagnostic during checkOccupiedPlacement().
    using pnr::route_detail::RouteTaskObserver;
    const RouteTaskObserver::Callback callback(observe);
    const auto old = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = old; });
    startMovingStageTimers(router);
    std::string reason;
    const auto trunk_work_at_start = work(Engine::moving_trunk);
    const bool completed = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    const auto trunk_work = work(Engine::moving_trunk) - trunk_work_at_start;
    require(completed && !router.routeStageSearchCancelled(), "Moving failed to reconnect 28547: " + reason);
    for (const auto &input : inputs)
        require(input && router.routeTaskIsComplete(*input), "an input of 28547 lost its route");
    const auto &input = *inputs[2];
    const auto *route = pnr::findBoundRoute(input.net, input.from, input.to, input.from_port,
                                            input.to_port, input.net_name);
    const auto driver = input.from->makeName(FULL_NAME_LIMIT);
    const auto result = std::format("Tried held I2={}, final sink=({},{})/{}, driver={}, fragments={}, trunk work={}",
                                    tried_held_input, trigger.to->coord.x, trigger.to->coord.y,
                                    trigger.to->pos, driver, route ? route->size() : 0, trunk_work);
    require(rejected_first_site, "the first fixed I2 route must fail. " + result);
    if (preserve_tree)
        require(!tried_held_input && trigger.to->coord == Coord{55, 77} && trigger.to->pos == 143 &&
                    input.from->coord == Coord{64, 77} && input.from->pos == slot,
                "Moving must retain the shared driver and retry the sink. " + result);
    else
        require(tried_held_input && trigger.to->coord == Coord{52, 80} && trigger.to->pos == 143,
                "Moving must exercise I2 at the sink site with verified Grounding. " + result);
    for (auto &sibling : siblings)
        require(router.routeTaskIsComplete(sibling), "Moving disconnected " + sibling.net_name);
    require(trunk_work <= 2 * pnr::route_detail::moving_trace_budget,
            "Moving spent too much trunk work on the captured placement. " + result);
    require(input.from == siblings.front().from && driver.ends_with("$14195") && route && route->size() <= 13,
            "the original driver must connect to 28547/I2 within 13 fragments. " + result);
}
// Check both sink retry and occupied driver placement with the captured I2 connections.
// Called by case894() and case8141().
// The input and sibling routes have independent bindings that require live completion checks.
} // namespace routing_engines
