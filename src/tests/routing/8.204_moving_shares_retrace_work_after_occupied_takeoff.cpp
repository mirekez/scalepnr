#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <filesystem>

namespace routing_engines
{
void case8204()
{
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    auto *driver = trigger.from;
    auto *sink = trigger.to;
    require(router.moving_trunks_stage && driver && sink && trigger.from_port == "Q" && trigger.to_port == "I4" &&
            driver->coord == Coord{56, 87} && driver->pos == 4 && sink->coord == Coord{59, 89} && sink->pos == 11 &&
            !router.routeTaskIsComplete(trigger), "expected pending Moving Trunks connection 13600/Q to 31348/I4");

    startMovingStageTimers(router);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(connected && router.routeTaskIsComplete(trigger), "13600/Q to 31348/I4 failed: " + reason);
    for (const auto &input : router.movingInputTasks(*driver))
        require(router.routeTaskIsComplete(input), std::format("unfinished driver input 13600/{}", input.to_port));
}
// Check that a refused Takeoff leaves enough work to finish the trunk and the driver's inputs.
// Called by runRoutingEngineRegression() for 8.204_moving_shares_retrace_work_after_occupied_takeoff.
// Each input has its own binding and may have changed source during Moving.
} // namespace routing_engines
