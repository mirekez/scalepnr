#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <filesystem>

namespace routing_engines
{
void case8131()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &task = checkpoint.trigger;
    require(task.from && task.from->makeName(FULL_NAME_LIMIT).ends_with("$2733") &&
            task.from_port == "O" && task.from->coord == fpga::Coord{51, 80} &&
            task.to && task.to->makeName(FULL_NAME_LIMIT).ends_with("$30996") &&
            task.to_port == "I1" && task.to->coord == fpga::Coord{52, 77} &&
            router.moving_trunks_stage && !router.routeTaskIsComplete(task),
            "expected the unfinished Moving Trunk from 2733/O to 30996/I1");

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, task, true);
    std::string reason;
    const bool routed = router.routeWithDriverMoving(task, nullptr, &reason);
    require(outer.finish(routed) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(task),
            "Moving failed to finish 30996/I1 within its connection limit. " + reason);
    const auto *route = pnr::findBoundRoute(task.net, task.from, task.to, task.from_port,
                                            task.to_port, task.net_name);
    require(route && !route->empty(), "30996/I1 has no committed route");
}
// Complete the captured trunk without spending the connection deadline on repeated packing checks.
// Called by runRoutingEngineRegression() for 8.131_moving_rechecks_driver_input_blockers.
} // namespace routing_engines
