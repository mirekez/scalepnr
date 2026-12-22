#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "UnstartedInputs.h"

#include <algorithm>
#include <filesystem>

namespace routing_engines
{
void case8165()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(router.moving_trunks_stage && trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$31356") &&
            trigger.from_port == "O" && trigger.from->coord == Coord{30, 72} &&
            trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$31372") &&
            trigger.to_port == "I1" && trigger.to->coord == Coord{30, 70} &&
            !router.routeTaskIsComplete(trigger), "expected the unfinished trunk from 31356/O to 31372/I1");
    const auto sibling = std::ranges::find_if(checkpoint.insts, [](auto *cell)
    {
        return cell && cell->makeName(FULL_NAME_LIMIT).ends_with("$31350");
    });
    // Locate the other sink of the physical source that reconnects I4.
    // Called by case8165() before the trigger can change any placements.
    require(sibling != checkpoint.insts.end() && (*sibling)->coord == Coord{33, 98}, "missing the other sink 31350");
    const auto slot = (*sibling)->pos;
    const auto sink = std::pair{trigger.to->tile.peer, trigger.to->pos};

    const UnstartedInputs unstarted(router, *trigger.from, router.fanout_route_todo);
    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    // An enclosing move holds the receiving cell. The independent request
    // can instead move the sink while preserving the original driver inputs.
    pnr::RouteDesign::MovingConnectionFailure input_failure;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason, nullptr, nullptr,
                                                        nullptr, &input_failure);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving failed to finish 31372/I1. " + reason);
    const bool moved_sink = sink != std::pair{trigger.to->tile.peer, trigger.to->pos};
    require(!moved_sink, "Moving displaced the held sink");
    const auto inputs = router.movingInputTasks(*trigger.from, trigger.net);
    require(inputs.size() == 6, "expected six inputs on 31356");
    for (const auto &input : inputs)
        require(router.routeTaskIsComplete(input) ||
                    ((input.to_port != "I4") && unstarted.unchanged(input)),
                "lost or unfinished input on 31356/" + input.to_port);
    require((*sibling)->coord == Coord{33, 98} && (*sibling)->pos == slot, "Moving displaced 31350");
    const auto branches = router.movingInputTasks(**sibling);
    const auto branch = std::ranges::find(branches, "I1", &Task::to_port);
    require(branch != branches.end() && router.routeTaskIsComplete(*branch), "lost the route to 31350/I1");
}
// Check both reconnected inputs and preserve any unstarted Fanouts at an unchanged driver.
// Called by runRoutingEngineRegression() for 8.165_moving_keeps_driver_near_its_inputs.
// The six physical input bindings need separate completion checks after nested moves.
} // namespace routing_engines
