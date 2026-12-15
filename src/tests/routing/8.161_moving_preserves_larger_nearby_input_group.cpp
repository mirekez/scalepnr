#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <filesystem>
#include <utility>

namespace routing_engines
{
void case8161()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    auto *driver = pnr::route_detail::movingSourcePlacementOwner(trigger.from);
    require(router.moving_trunks_stage && driver && driver->makeName(FULL_NAME_LIMIT).ends_with("$31171") &&
            trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$31170") &&
            trigger.to_port == "I3" && !router.routeTaskIsComplete(trigger), "expected 31171 to drive 31170/I3");
    const auto site = std::pair{driver->tile.peer, driver->pos};
    require(router.movingInputTasks(*driver).size() == 4, "expected four ordinary inputs on 31171");
    const auto original_inputs = router.movingInputTasks(*trigger.to);
    require(original_inputs.size() == 4, "expected three other inputs on 31170");

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving did not finish 31170/I3. " + reason);
    require(site == std::pair{driver->tile.peer, driver->pos}, "Moving displaced the larger group of inputs");
    const auto inputs = router.movingInputTasks(*trigger.to, trigger.net);
    require(inputs.size() == 4, "missing an input after placing 31170");
    for (const auto &input : inputs)
        require(router.routeTaskIsComplete(input), "unfinished input of 31170 on " + input.to_port);
    for (auto *cell : checkpoint.insts)
        if (cell && cell->makeName(FULL_NAME_LIMIT).ends_with("$9339"))
        {
            const auto pins = router.movingInputTasks(*cell);
            const auto data = std::ranges::find(pins, "D", &Task::to_port);
            require(data != pins.end() && router.routeTaskIsComplete(*data), "lost 31170's route to 9339/D");
            return;
        }
    require(false, "missing output sink 9339");
}
// Preserve four nearby inputs while moving the other endpoint and restoring its displaced output.
// Called by runRoutingEngineRegression() for 8.161_moving_preserves_larger_nearby_input_group.
// Each input has an independent route binding and the output sink is identified by its design name.
} // namespace routing_engines
