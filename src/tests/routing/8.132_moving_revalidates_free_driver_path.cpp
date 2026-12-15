#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <filesystem>

namespace routing_engines
{
void case8132()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &task = checkpoint.trigger;
    require(task.from && task.from->makeName(FULL_NAME_LIMIT).ends_with("$10135") &&
            task.from_port == "Q" && task.from->coord == fpga::Coord{33, 85} &&
            task.to && task.to->makeName(FULL_NAME_LIMIT).ends_with("$31004") &&
            task.to_port == "I0" && task.to->coord == fpga::Coord{52, 76} &&
            router.moving_trunks_stage && !router.routeTaskIsComplete(task),
            "expected the unfinished Moving Trunk from 10135/Q to 31004/I0");

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, task, true);
    std::string reason;
    const bool routed = router.routeWithDriverMoving(task, nullptr, &reason);
    require(outer.finish(routed) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(task),
            "Moving failed to finish 31004/I0 within its connection limit. " + reason);
    const auto *route = pnr::findBoundRoute(task.net, task.from, task.to, task.from_port,
                                            task.to_port, task.net_name);
    require(route && fpga::isRouteComplete(*route), "31004/I0 has no committed route");
}
// Complete the captured trunk when the fixed search misses the free placement path.
// Called by runRoutingEngineRegression() for 8.132_moving_revalidates_free_driver_path.
} // namespace routing_engines
