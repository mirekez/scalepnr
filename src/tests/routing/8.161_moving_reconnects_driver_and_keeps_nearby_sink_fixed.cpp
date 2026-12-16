#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <algorithm>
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
    const auto driver_site = std::pair{driver->tile.peer, driver->pos};
    const auto sink_site = std::pair{trigger.to->tile.peer, trigger.to->pos};
    for (auto *cell : {driver, trigger.to})
    {
        const auto inputs = router.movingInputTasks(*cell);
        require(inputs.size() == 4, "expected four inputs on each endpoint");
        for (const auto &input : inputs)
            require(!router.routeTaskIsComplete(input), "unexpected completed input before Moving");
    }
    const auto load = std::ranges::find_if(checkpoint.insts, [&](auto *cell)
    {
        return cell && cell->makeName(FULL_NAME_LIMIT).ends_with("$9339");
    });
    require(load != checkpoint.insts.end(), "missing output sink 9339");
    const auto output_connected = [&]
    {
        const auto pins = router.movingInputTasks(**load);
        const auto data = std::ranges::find(pins, "D", &Task::to_port);
        return data != pins.end() && router.routeTaskIsComplete(*data);
    };
    // Check the original output branch from 31170 to 9339/D.
    // Called by case8161() before and after routing the trunk.
    require(output_connected(), "expected an existing route to 9339/D");

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving did not finish 31170/I3. " + reason);
    require(sink_site == std::pair{trigger.to->tile.peer, trigger.to->pos}, "Moving displaced the nearby sink");
    require(driver_site != std::pair{driver->tile.peer, driver->pos}, "expected relocation of 31171");
    const auto inputs = router.movingInputTasks(*driver);
    require(inputs.size() == 4, "missing an input after moving 31171");
    for (const auto &input : inputs)
        require(router.routeTaskIsComplete(input), "unfinished input of 31171 on " + input.to_port);
    require(output_connected(), "lost 31170's route to 9339/D");
}
// Reconnect the moved driver while preserving the nearby sink and its existing output.
// Called by runRoutingEngineRegression() for 8.161_moving_reconnects_driver_and_keeps_nearby_sink_fixed.
// Each input has a separate binding whose completion must be checked independently.
} // namespace routing_engines
