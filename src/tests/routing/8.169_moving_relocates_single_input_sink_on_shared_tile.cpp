#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <algorithm>
#include <filesystem>
#include <utility>

namespace routing_engines
{
void case8169()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(router.moving_trunks_stage && trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$37635") &&
            trigger.from_port == "O" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$9326") &&
            trigger.to_port == "D" && !router.routeTaskIsComplete(trigger), "expected 37635/O to 9326/D");
    require(trigger.from->coord == Coord{55, 89} && trigger.from->tile.peer == trigger.to->tile.peer,
            "expected both endpoints in the original Tile");
    const auto driver_site = std::pair{trigger.from->tile.peer, trigger.from->pos};
    const auto load = std::ranges::find_if(checkpoint.insts, [&](auto *cell)
    {
        return cell && cell->makeName(FULL_NAME_LIMIT).ends_with("$28267");
    });
    require(load != checkpoint.insts.end(), "missing the original load of 9326/Q");
    const auto inputs = router.movingInputTasks(**load);
    const auto branch = std::ranges::find(inputs, "I2", &Task::to_port);
    require(branch != inputs.end() && branch->from == trigger.to && router.routeTaskIsComplete(*branch),
            "expected a complete connection from 9326/Q to 28267/I2");

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving did not connect 9326/D. " + reason);
    require(driver_site == std::pair{trigger.from->tile.peer, trigger.from->pos},
            "Moving displaced the multi-input driver of 9326/D");
    require(router.routeTaskIsComplete(*branch), "lost 9326/Q to 28267/I2");
    const auto sink_inputs = router.movingInputTasks(*trigger.to);
    for (const auto port : {"D", "CE", "R"})
    {
        const auto input = std::ranges::find(sink_inputs, port, &Task::to_port);
        require(input != sink_inputs.end() && router.routeTaskIsComplete(*input),
                "unfinished input of 9326 on " + std::string(port));
    }
}
// Connect a single ordinary input without moving its multi-input driver on the same Tile.
// Called by runRoutingEngineRegression() for 8.169_moving_relocates_single_input_sink_on_shared_tile.
// The data and two distributed controls each require their own connection check.
} // namespace routing_engines
