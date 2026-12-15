#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <filesystem>

namespace routing_engines
{
void case8157()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(router.moving_trunks_stage && trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$31409") &&
            trigger.from_port == "O" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$31414") &&
            trigger.to_port == "I5" && !router.routeTaskIsComplete(trigger), "expected 31409/O to 31414/I5");
    const auto original = router.movingInputTasks(*trigger.from, trigger.net);
    const auto first = std::ranges::find(original, "I0", &Task::to_port);
    require(first != original.end() && first->from && first->from->makeName(FULL_NAME_LIMIT).ends_with("$31403"),
            "expected 31403/O to drive 31409/I0");
    const auto upstream_site = std::pair{first->from->tile.peer, first->from->pos};

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving could not finish 31409/O to 31414/I5. " + reason);
    const auto inputs = router.movingInputTasks(*trigger.from, trigger.net);
    require(inputs.size() == 6, "expected all six inputs of 31409");
    for (const auto &input : inputs)
        require(router.routeTaskIsComplete(input), "unfinished input of 31409 on " + input.to_port);
    require(upstream_site == std::pair{first->from->tile.peer, first->from->pos},
            "moving 31409 should preserve the nearby driver of I0");
}
// Reconnect the first input from its original driver before displacing a chain of upstream cells.
// Called by runRoutingEngineRegression() for 8.157_moving_retries_nearby_first_trunk_input.
// Each of the six physical input routes has its own binding and completion state.
} // namespace routing_engines
