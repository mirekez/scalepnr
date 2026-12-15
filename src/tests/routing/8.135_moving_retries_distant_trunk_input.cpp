#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <filesystem>

namespace routing_engines
{
void case8135()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$12323") &&
            trigger.from_port == "Q" && trigger.from->coord == Coord{24, 79} &&
            trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$30667") &&
            trigger.to_port == "I3" && trigger.to->coord == Coord{23, 101} &&
            router.moving_trunks_stage && !router.routeTaskIsComplete(trigger),
            "expected the unfinished Moving Trunk from 12323/Q to 30667/I3");

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool routed = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(routed) && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            "Moving failed to finish 30667/I3 within the connection limit. " + reason);

    const auto inputs = router.movingInputTasks(*trigger.from, trigger.net);
    const auto data = std::ranges::find_if(inputs, [](const Task &task)
    {
        return task.to_port == "D" && task.from_port == "Q" && task.from &&
               task.from->makeName(FULL_NAME_LIMIT).ends_with("$12690");
    });
    // Locate the input whose early relocation originally displaced a long chain of drivers.
    // Called by case8135() on the final bindings of 12323.
    require(data != inputs.end() && router.routeTaskIsComplete(*data),
            "Moving left 12690/Q to 12323/D disconnected");
}
// Finish the trigger and its distant input without exhausting the outer connection timer.
// Called by runRoutingEngineRegression() for 8.135_moving_retries_distant_trunk_input.
} // namespace routing_engines
