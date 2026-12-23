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
enum class InputPlacementCase { protect_landing, replace_landing, keep_siblings, retry_with_siblings };

inline void checkOccupiedPlacement(InputPlacementCase scenario)
{
    const bool retry_sink = scenario == InputPlacementCase::retry_with_siblings;
    const bool preserve_tree = scenario == InputPlacementCase::keep_siblings || retry_sink;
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
    const std::vector<fpga::RouteCutNode> cuts{
        {{53, 80}, fpga::CB_NODE_DST, 2305}, {{62, 80}, fpga::CB_NODE_SRC, 2305}};
    const auto displaced = fpga::findNetRouteCutVictims(cuts);
    require(displaced.size() == 3, "the occupied I2 alternative must have three affected routes");
    // With eight siblings, protection forces the sink retry even when a replacement is feasible.
    if (retry_sink || scenario == InputPlacementCase::protect_landing)
        for (const auto &owner : displaced)
            owner.net->route_protected = true;
    const auto slot = siblings.front().from->pos;
    std::array<std::optional<Task>, 5> inputs;
    inputs[1] = trigger;
    bool tried_driver_move = false;
    bool reached_second_site = false;
    std::optional<Task> output;
    bool rejected_first_site = false;
    bool reached_first_site = false;
    std::optional<std::uint64_t> i2_start;
    std::uint64_t i2_work = 0;
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (!entering && task.from == trigger.to && task.from_port == "O" && task.to &&
            task.to_port == "I0" && task.to->makeName(FULL_NAME_LIMIT).ends_with("$28562"))
            output = task;
        if (task.to != trigger.to || task.to_port.size() != 2 || task.to_port[0] != 'I' ||
            task.to_port[1] < '0' || task.to_port[1] > '4')
            return;
        if (task.to->coord == Coord{52, 80} && task.to->pos == 143)
            reached_first_site = true;
        if (operation == "routeWithDriverMoving" && task.to_port == "I2")
        {
            if (entering)
            {
                require(!i2_start, "recursive I2 relocation reentered its own input");
                tried_driver_move = true;
                i2_start = work(Engine::moving_trunk);
            }
            else
            {
                require(i2_start.has_value(), "I2 relocation returned without an entry");
                i2_work += work(Engine::moving_trunk) - *i2_start;
                i2_start.reset();
            }
        }
        if (!entering && operation == "routeFanoutTask" && task.to_port == "I2" &&
            task.to->coord == Coord{52, 80} && task.to->pos == 143 && !router.routeTaskIsComplete(task))
            rejected_first_site = true;
        if (task.to->coord == Coord{55, 77} && task.to->pos == 143)
            reached_second_site = true;
        if (!entering && router.routeTaskIsComplete(task))
            inputs[task.to_port[1] - '0'] = task;
    };
    // Distinguish driver relocation from a fixed-site probe and record placement retries.
    // Called by TaskCongestionDiagnostic during checkOccupiedPlacement().
    using pnr::route_detail::RouteTaskObserver;
    const RouteTaskObserver::Callback callback(observe);
    const auto old = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = old; });
    startMovingStageTimers(router);
    std::string reason;
    const auto trunk_work_at_start = work(Engine::moving_trunk);
    // The ordinary pass keeps all neighbors in place regardless of the number of siblings.
    // Start the five-sibling replay in the pass that can actually displace the driver.
    const bool completed = preserve_tree
        ? router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason)
        : router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason, false, nullptr, nullptr, nullptr,
                                      std::pair{trigger.to->coord, trigger.to->pos}, /*allow_child_moves=*/true);
    const auto trunk_work = work(Engine::moving_trunk) - trunk_work_at_start;
    require(completed && !router.routeStageSearchCancelled(), "Moving failed to reconnect 28547: " + reason);
    for (const auto &input : inputs)
        require(input && router.routeTaskIsComplete(*input), "an input of 28547 lost its route");
    const auto &input = *inputs[2];
    const auto *route = pnr::findBoundRoute(input.net, input.from, input.to, input.from_port,
                                            input.to_port, input.net_name);
    const auto driver = input.from->makeName(FULL_NAME_LIMIT);
    const auto result = std::format("Tried Moving I2={}, final sink=({},{})/{}, driver={}, fragments={}, trunk work={}, I2 work={}",
                                    tried_driver_move, trigger.to->coord.x, trigger.to->coord.y,
                                    trigger.to->pos, driver, route ? route->size() : 0, trunk_work, i2_work);
    require(preserve_tree ? reached_first_site : rejected_first_site,
            "Moving bypassed the first sink site. " + result);
    require(output && router.routeTaskIsComplete(*output), "lost the connection to 28562/I0");
    if (retry_sink)
        require(!tried_driver_move && reached_second_site && output->to->coord == Coord{56, 87} &&
                    trigger.to->coord != Coord{52, 80} &&
                    input.from->coord == Coord{64, 77} && input.from->pos == slot,
                "Moving must retain the shared driver and retry the sink. " + result);
    else if (scenario == InputPlacementCase::replace_landing || preserve_tree)
    {
        if (preserve_tree)
            require(!tried_driver_move && !reached_second_site && output->to->coord == Coord{56, 87},
                    "the replacement should preserve the shared driver and first site. " + result);
        else
            require(tried_driver_move, "the reduced tree did not exercise I2 relocation. " + result);
        require(input.from->coord == Coord{64, 77} && input.from->pos == slot &&
                    trigger.to->coord == Coord{52, 80} && trigger.to->pos == 143 &&
                    route && route->size() <= 10 && fpga::isRouteComplete(traceToDriver(*route)),
                "Moving lost the short I2 route at the original driver. " + result);
        for (const auto &owner : displaced)
        {
            const auto *live = fpga::routeBindingStorage(owner.net->routes[owner.binding_index]);
            require(live && fpga::isRouteComplete(traceToDriver(*live)),
                    "a displaced route lost its connection to its driver");
        }
        for (const auto &cut : cuts)
        {
            auto &tile = *checkpoint.device.getTile(cut.tile.x, cut.tile.y);
            const auto owners = fpga::findNetOwnersByNode(tile, cut.type, cut.node);
            require(owners.size() == 1 && owners.front().net == input.net &&
                        fpga::routeBindingStorage(input.net->routes[owners.front().binding_index]) == route,
                    "I2 did not take ownership of the occupied JUMP");
        }
    }
    else
        require(tried_driver_move && input.from->coord != Coord{64, 77} &&
                    trigger.to->coord == Coord{52, 80} && trigger.to->pos == 143,
                "Moving must exercise I2 at the sink site with verified Landing. " + result);
    for (auto &sibling : siblings)
    {
        require(router.routeTaskIsComplete(sibling), "Moving disconnected " + sibling.net_name);
        const auto *branch = pnr::findBoundRoute(sibling.net, sibling.from, sibling.to, sibling.from_port,
                                                 sibling.to_port, sibling.net_name);
        require(branch && fpga::isRouteComplete(traceToDriver(*branch)),
                "Moving left a fork without a driver on " + sibling.net_name);
    }
    // The two I2 scans include their recursive work. Other connections
    // have the same separate limit as the run without driver relocation.
    constexpr auto scan_limit = 2 * pnr::route_detail::moving_trace_budget;
    require(!i2_start && i2_work <= 2 * scan_limit,
            "Moving exceeded the two I2 scans. " + result);
    require(trunk_work - i2_work <= scan_limit,
            "Moving exceeded the other connections' trunk allowance. " + result);
    require(input.from == siblings.front().from && driver.ends_with("$14195") && route &&
                route->size() <= (preserve_tree ? 26u : 13u),
            "the route from the original driver to 28547/I2 exceeded the captured length. " + result);
}
// Verify driver and sink placement, the eight sibling routes and replacement of the occupied Landing.
// Called by case894(), case8141(), case8186() and case8200().
// The input and sibling routes have independent bindings that require live completion checks.
} // namespace routing_engines
