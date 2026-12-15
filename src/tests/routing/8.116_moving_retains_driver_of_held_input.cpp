#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <algorithm>
#include <filesystem>

namespace routing_engines
{
void case8116()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$14205") &&
                trigger.from_port == "Q" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28622") &&
                trigger.to_port == "I2" && !router.routeTaskIsComplete(trigger),
            "expected the unfinished Fanout from 14205/Q to 28622/I2");

    auto inputs = router.movingInputTasks(*trigger.to, trigger.net);
    const auto other = std::ranges::find_if(inputs, [&](const auto &input)
    {
        return input.to == trigger.to && input.to_port == "I0";
    });
    require(other != inputs.end() && other->from && other->from->makeName(FULL_NAME_LIMIT).ends_with("$28607") &&
                other->from->tile.peer, "missing input 28607/O to 28622/I0");
    auto *driver = other->from;
    auto *original_tile = driver->tile.peer;
    const auto original_slot = driver->pos;

    startMovingStageTimers(router);
    std::string reason;
    const bool completed = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(completed && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving failed to connect 28622/I2: " + reason);
    require(driver->tile.peer == original_tile && driver->pos == original_slot,
            "Moving displaced 28607 despite an available route from its original placement");
    require(router.routeTaskIsComplete(*other), "Moving left 28607/O to 28622/I0 disconnected");
}
// Reconnect an ordinary input driver from its existing placement after a refused occupied path.
// Called by runRoutingEngineRegression() for 8.116_moving_retains_driver_of_held_input.
} // namespace routing_engines
