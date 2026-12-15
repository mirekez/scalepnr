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

    std::optional<Task> held_input, displaced_input;
    const auto observe = [&](const Task &task, std::string_view, bool entering)
    {
        if (entering || !task.to || !router.routeTaskIsComplete(task))
            return;
        if (task.to_port == "I0" && task.to->makeName(FULL_NAME_LIMIT).ends_with("$31321"))
            held_input = task;
        if (task.to_port == "I2" && task.to->makeName(FULL_NAME_LIMIT).ends_with("$37327"))
            displaced_input = task;
    };
    // Keep the two completed input bindings so that a subsequent move cannot silently lose one.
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
    require(displaced_input && router.routeTaskIsComplete(*displaced_input), "Moving left 37327/I2 disconnected");
}
// Require the enclosing move to reconnect both Fanouts within the normal connection deadline.
// Called by runRoutingEngineRegression() for 8.134_moving_finishes_displaced_fanout_at_held_sink.
} // namespace routing_engines
