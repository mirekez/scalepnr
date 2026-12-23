#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"

#include <filesystem>
#include <format>
#include <utility>

namespace routing_engines
{
void case8195()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    using pnr::route_detail::RouteTaskObserver;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->coord == Coord{0, 148} && trigger.from_port == "O" &&
            trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$12428") &&
            trigger.to_port == "D" && trigger.to->coord == Coord{17, 75} && !router.routeTaskIsComplete(trigger),
            "expected the fixed input driving 12428/D");
    const auto pending = std::ranges::find_if(router.route_todo, [&](const Task &task)
    {
        return task.from == trigger.to && task.from_port == "Q" && task.to && task.to_port == "I3" &&
               task.to->makeName(FULL_NAME_LIMIT).ends_with("$30558");
    });
    // Find the pending output trunk that must follow the relocated register.
    // Called by find_if() in case8195().
    require(pending != router.route_todo.end() && !router.routeTaskIsComplete(*pending),
            "expected pending 12428/Q to 30558/I3");
    const Task output = *pending;
    auto &owner = checkpoint.module->nets.at(3963).routes.at(0);
    const auto *path = fpga::routeBindingStorage(owner);
    require(path && path->size() > 1 && path->at(1).from == Coord{25, 84} && path->at(1).jump == 4084 &&
            path->at(1).to == Coord{22, 83} && path->at(1).dst == 4083,
            "expected the occupied departure on 12667/Q to 12300/D");
    const auto owner_name = owner.route_name;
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
    size_t owner_moves = 0;
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (entering && operation == "routeWithDriverMoving" && task.net_name == owner_name)
            ++owner_moves;
    };
    // Count even rolled-back requests to move the driver of 12300/D.
    // Called by TaskCongestionDiagnostic during case8195().
    const RouteTaskObserver::Callback callback(observe);
    const auto old = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = old; });
    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest active(router, trigger, true);
    std::string reason;
    const bool moved = active.finish(router.routeWithDriverMoving(trigger, nullptr, &reason));
    require(owner_moves == 0, "Moving relocated the owner of a Takeoff with no reachable placement");
    require(moved && router.routeTaskIsComplete(trigger) && router.routeTaskIsComplete(output) &&
            !router.routeStageSearchCancelled(), std::format("failed to reconnect 12428 and 30558 ({})", reason));
    for (auto &task : complete)
    {
        router.canonicalizeRouteTaskSource(task);
        require(router.routeTaskIsComplete(task), std::format("Moving disconnected {}", task.net_name));
    }
}
// Replay an occupied Takeoff whose continuation fails before any sink placement can use it.
// Called by runRoutingEngineRegression() for 8.195_moving_checks_takeoff_path_before_relocating_owner.
} // namespace routing_engines
