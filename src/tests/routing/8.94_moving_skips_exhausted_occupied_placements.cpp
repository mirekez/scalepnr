#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"
#include "TraceRouteCommon.h"

#include <array>
#include <filesystem>
#include <format>
#include <optional>
#include <utility>

namespace routing_engines
{
void case894()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28547") && trigger.to_port == "I1" &&
                trigger.to->coord == Coord{56, 89},
            "the checkpoint must start before Moving reconnects 28547/I1");

    std::array<std::optional<Task>, 5> inputs;
    inputs[1] = trigger;
    bool tried_first_site = false;
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (task.to != trigger.to || task.to_port.size() != 2 || task.to_port[0] != 'I' ||
            task.to_port[1] < '0' || task.to_port[1] > '4')
            return;
        if (entering && operation == "driverMoving" && task.to_port == "I2" &&
            task.to->coord == Coord{55, 82} && task.to->pos == 143)
            tried_first_site = true;
        if (!entering && router.routeTaskIsComplete(task))
            inputs[task.to_port[1] - '0'] = task;
    };
    // Remember the held input search and the live connections to each input of the moved cell.
    // Called by TaskCongestionDiagnostic on entry and exit of each recursive routing call.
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
    const auto result = std::format("Tried first site={}, final sink=({},{})/{}, driver={}, fragments={}, trunk work={}",
                                    tried_first_site, trigger.to->coord.x, trigger.to->coord.y,
                                    trigger.to->pos, driver, route ? route->size() : 0, trunk_work);
    const bool first_site = trigger.to->coord == Coord{55, 82} && trigger.to->pos == 143;
    const bool alternate_site = trigger.to->coord == Coord{69, 77} && trigger.to->pos == 11;
    require(tried_first_site && (first_site || alternate_site),
            "Moving must exercise the original held input and complete a checked sink placement. " + result);
    require(trunk_work <= 2 * pnr::route_detail::moving_trace_budget,
            "Moving spent too much trunk work on the captured placement. " + result);
    require(driver.ends_with("$14195") && route && route->size() <= 13,
            "the original driver must connect to 28547/I2 within 13 fragments. " + result);
}
// Bound work and verify the live input routes when the initial occupied Grounding probe exhausts.
// Called by runRoutingEngineRegression() for 8.94_moving_skips_exhausted_occupied_placements.
// Each input has a separate route binding whose live completion must be checked after rollback.
} // namespace routing_engines
