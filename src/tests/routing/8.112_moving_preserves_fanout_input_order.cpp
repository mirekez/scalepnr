#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <algorithm>
#include <filesystem>

namespace routing_engines
{
void case8112()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$1809") &&
                trigger.from_port == "O" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28642") &&
                trigger.to_port == "I0" && !router.routeTaskIsComplete(trigger),
            "expected an unfinished Fanout from 1809/O to 28642/I0");
    const auto driver = std::ranges::find_if(checkpoint.insts, [](auto *cell)
    {
        return cell && cell->makeName(FULL_NAME_LIMIT).ends_with("$12622");
    });
    require(driver != checkpoint.insts.end() && (*driver)->tile.peer, "missing placed driver 12622");
    auto *original_tile = (*driver)->tile.peer;
    const auto original_slot = (*driver)->pos;

    startMovingStageTimers(router);
    std::string reason;
    const bool completed = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(completed && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving failed to connect 28642/I0: " + reason);
    require((*driver)->tile.peer == original_tile && (*driver)->pos == original_slot,
            "28642/I1 displaced its previously placed driver 12622");
    const auto inputs = router.movingInputTasks(*trigger.to, trigger.net);
    for (const auto *pin : {"I1", "I2", "I3", "I5"})
        require(std::ranges::any_of(inputs, [&](const Task &input)
        {
            return input.to == trigger.to && input.to_port == pin && router.routeTaskIsComplete(input);
        }), "incomplete Fanout input after moving 28642/" + std::string(pin));
}
// Reconnect 28642 and retain the placed driver of its second input within the normal deadline.
// Called by runRoutingEngineRegression() for 8.112_moving_preserves_fanout_input_order.
// Each input has its own binding whose current endpoints and completion must be checked.
} // namespace routing_engines
