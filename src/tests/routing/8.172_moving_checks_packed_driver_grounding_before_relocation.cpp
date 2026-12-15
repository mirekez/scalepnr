#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <algorithm>
#include <filesystem>

namespace routing_engines
{
void case8172()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    auto *driver = pnr::route_detail::movingSourcePlacementOwner(trigger.from);
    require(router.moving_trunks_stage && driver && driver != trigger.from &&
            driver->makeName(FULL_NAME_LIMIT).ends_with("$31403") &&
            trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$2394") && trigger.from_port == "O" &&
            trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$31409") &&
            trigger.to_port == "I0" && !router.routeTaskIsComplete(trigger), "expected 2394/O to 31409/I0");
    const auto inputs = router.movingInputTasks(*driver);
    require(inputs.size() == 5, "expected five active inputs of 31403");
    const auto sink_inputs = router.movingInputTasks(*trigger.to);
    const auto sibling = std::ranges::find(sink_inputs, "I5", &Task::to_port);
    require(sibling != sink_inputs.end() && router.routeTaskIsComplete(*sibling), "missing route to 31409/I5");
    const auto old_tile = driver->tile.peer;
    const auto old_slot = driver->pos;

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving did not finish 31409/I0. " + reason);
    require(router.routeTaskIsComplete(*sibling), "lost the existing connection to 31409/I5");
    if (driver->tile.peer != old_tile || driver->pos != old_slot)
        for (const auto &input : inputs)
            require(router.routeTaskIsComplete(input), "unfinished input on 31403/" + input.to_port);
}
// Verify a packed driver's connection and the inputs affected by relocating the driver.
// Called by runRoutingEngineRegression() for 8.172_moving_checks_packed_driver_grounding_before_relocation.
// Each of the five driver inputs has a separate route binding.
} // namespace routing_engines
