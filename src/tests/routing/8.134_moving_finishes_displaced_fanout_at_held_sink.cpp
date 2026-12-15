#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"

#include <filesystem>
#include <optional>
#include <utility>

namespace routing_engines
{
void case8134()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    using pnr::route_detail::RouteTaskObserver;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$2276") &&
            trigger.from_port == "O" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$37329") &&
            trigger.to_port == "I3" && router.moving_trunks_stage && !router.routeTaskIsComplete(trigger),
            "expected the unfinished Moving Trunk from 2276/O to 37329/I3");

    const auto sibling = std::ranges::find_if(checkpoint.insts, [](auto *cell)
    {
        return cell && cell->makeName(FULL_NAME_LIMIT).ends_with("$37327");
    });
    // Locate the cell that an early move of the shared driver can displace.
    // Called by case8134() before routing starts.
    require(sibling != checkpoint.insts.end() && (*sibling)->tile.peer, "missing placed 37327");
    const auto original = std::pair{(*sibling)->tile.peer, (*sibling)->pos};
    const auto inputs = router.movingInputTasks(**sibling);
    const auto complete_input = std::ranges::find_if(inputs, [&](const Task &task)
    {
        return task.to_port == "I2" && router.routeTaskIsComplete(task);
    });
    // Identify any existing I2 binding that Moving must keep connected.
    // Called by case8134() before the enclosing request.

    std::optional<Task> held_input, displaced_input;
    bool moved = false;
    const auto observe = [&](const Task &task, std::string_view, bool entering)
    {
        moved |= original != std::pair{(*sibling)->tile.peer, (*sibling)->pos};
        if (entering || !task.to)
            return;
        if (task.to_port == "I0" && task.to->makeName(FULL_NAME_LIMIT).ends_with("$31321") &&
            router.routeTaskIsComplete(task))
            held_input = task;
        if (task.to_port == "I2" && task.to == *sibling)
            displaced_input = task;
    };
    // Observe placement changes and the two input bindings affected by the shared source.
    // Called by TaskCongestionDiagnostic during the captured driver move.
    const RouteTaskObserver::Callback callback(observe);
    const auto old = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = old; });

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool routed = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(routed) && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            "Moving failed to finish 37329/I3 within the connection limit. " + reason);
    require(held_input && router.routeTaskIsComplete(*held_input), "Moving left 31321/I0 disconnected");
    if (displaced_input || moved || original != std::pair{(*sibling)->tile.peer, (*sibling)->pos})
        require(displaced_input && router.routeTaskIsComplete(*displaced_input), "Moving left 37327/I2 disconnected");
    else if (complete_input != inputs.end())
        require(router.routeTaskIsComplete(*complete_input), "Moving discarded the original 37327/I2 binding");
}
// Require the held input and every displaced Fanout to survive the enclosing move.
// Called by runRoutingEngineRegression() for 8.134_moving_finishes_displaced_fanout_at_held_sink.
} // namespace routing_engines
