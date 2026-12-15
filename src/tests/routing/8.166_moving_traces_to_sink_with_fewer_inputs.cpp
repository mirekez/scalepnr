#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <algorithm>
#include <filesystem>
#include <utility>

namespace routing_engines
{
void case8166()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(router.moving_trunks_stage && trigger.from && trigger.from->coord == Coord{30, 87} &&
            trigger.from_port == "O" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$31400") &&
            trigger.to_port == "I5" && trigger.to->coord == Coord{33, 101} && !router.routeTaskIsComplete(trigger),
            "expected the unfinished Moving Trunk to 31400/I5");
    const auto cell = [&](std::string_view name)
    {
        const auto found = std::ranges::find_if(checkpoint.insts, [&](auto *inst)
        {
            return inst && inst->makeName(FULL_NAME_LIMIT).ends_with(name);
        });
        require(found != checkpoint.insts.end() && (*found)->tile.peer, "missing placed cell " + std::string(name));
        return *found;
    };
    // Locate a physical cell in the restored design by its logical name.
    // Called by case8166() for the packed driver and the two loads of the sink.
    // The checkpoint preserves instance order and stores the names on separate cells.
    auto *driver = cell("$31396");
    const auto site = std::pair{driver->coord, driver->pos};
    require(driver->tile.peer == trigger.from->tile.peer && driver->pos != trigger.from->pos,
            "expected the original packed output of 31396");
    const auto output_site = std::pair{trigger.from->coord, trigger.from->pos};

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving did not connect 31400/I5. " + reason);
    require(site == std::pair{driver->coord, driver->pos} &&
                output_site == std::pair{trigger.from->coord, trigger.from->pos},
            "Moving displaced the packed driver of 31400/I5");
    const auto inputs = router.movingInputTasks(*trigger.to);
    require(inputs.size() == 6, "expected six inputs at 31400");
    for (const auto &task : inputs)
        require(router.routeTaskIsComplete(task), "unfinished input of 31400 on " + task.to_port);
    for (const auto name : {"$31401", "$31403"})
    {
        const auto tasks = router.movingInputTasks(*cell(name));
        const auto load = std::ranges::find(tasks, "I0", &Task::to_port);
        require(load != tasks.end() && router.routeTaskIsComplete(*load), "lost output to " + std::string(name));
    }
}
// Keep the packed driver in place while reconnecting a sink with fewer other inputs.
// Called by runRoutingEngineRegression() for 8.166_moving_traces_to_sink_with_fewer_inputs.
} // namespace routing_engines
