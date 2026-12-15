#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <filesystem>

namespace routing_engines
{
void case8153()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(router.moving_trunks_stage && trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$31341") &&
            trigger.from_port == "O" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$31343") &&
            trigger.to_port == "I0" && !router.routeTaskIsComplete(trigger), "expected 31341/O to 31343/I0");

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving could not finish 31341/O to 31343/I0. " + reason);
    const auto inputs = router.movingInputTasks(*trigger.from, trigger.net);
    require(inputs.size() == 6, "expected all six input tasks at 31341");
    for (const auto &input : inputs)
        require(router.routeTaskIsComplete(input), "unfinished input of 31341 on " + input.to_port);
}
// Keep the completed inputs when a distant driver needs to move to reconnect another pin.
// Called by runRoutingEngineRegression() for 8.153_moving_reconnects_distant_input_after_routing_siblings.
// Each input has independent route storage and a distinct logical source.
} // namespace routing_engines
