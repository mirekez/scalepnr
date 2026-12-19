#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "UnstartedInputs.h"

#include <filesystem>

namespace routing_engines
{
void case8133()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &task = checkpoint.trigger;
    require(task.from && task.from->makeName(FULL_NAME_LIMIT).ends_with("$31337") &&
            task.from_port == "O" && task.from->coord == fpga::Coord{33, 92} &&
            task.to && task.to->makeName(FULL_NAME_LIMIT).ends_with("$31341") &&
            task.to_port == "I5" && task.to->coord == fpga::Coord{30, 88} &&
            router.moving_trunks_stage && !router.routeTaskIsComplete(task),
            "expected the unfinished Moving Trunk from 31337/O to 31341/I5");

    const UnstartedInputs unstarted(router, *task.from, router.fanout_route_todo);
    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, task, true);
    std::string reason;
    const bool routed = router.routeWithDriverMoving(task, nullptr, &reason);
    require(outer.finish(routed) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(task),
            "Moving failed to finish 31341/I5 within its connection limit. " + reason);
    const auto *route = pnr::findBoundRoute(task.net, task.from, task.to, task.from_port,
                                            task.to_port, task.net_name);
    require(route && fpga::isRouteComplete(*route), "31341/I5 has no committed route");
    const auto inputs = router.movingInputTasks(*task.from, task.net);
    const auto shared = std::ranges::find_if(inputs, [](const auto &input)
    {
        return input.to_port == "I1" && input.from_port == "Q" && input.from &&
               input.from->makeName(FULL_NAME_LIMIT).ends_with("$12610");
    });
    // Find the shared driver whose input could not connect at the first four sites.
    // Called by case8133() on the driver inputs after the outer move returns.
    require(shared != inputs.end() && (router.routeTaskIsComplete(*shared) || unstarted.unchanged(*shared)),
            "Moving left 12610/Q to 31337/I1 disconnected");
}
// Require the shared input on a moved driver and preserve its original request at a fixed driver.
// Called by runRoutingEngineRegression() for 8.133_moving_finishes_last_driver_placement.
} // namespace routing_engines
