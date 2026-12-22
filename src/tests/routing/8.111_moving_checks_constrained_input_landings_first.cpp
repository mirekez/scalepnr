#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "MovingRollback.h"
#include "UnstartedInputs.h"

#include <algorithm>
#include <filesystem>

namespace routing_engines
{
static void checkConstrainedInputLandings(moving_checkpoint::MovingCheckpoint &checkpoint, bool hold_driver)
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    auto &router = checkpoint.tech.route;
    auto trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$2492") &&
                trigger.from_port == "O" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$31171") &&
                trigger.to_port == "I2" && !router.routeTaskIsComplete(trigger),
            "expected the unfinished Moving Trunk to 31171/I2");
    const auto sibling = std::ranges::find_if(checkpoint.insts, [](auto *cell)
    {
        return cell && cell->makeName(FULL_NAME_LIMIT).ends_with("$31170");
    });
    require(sibling != checkpoint.insts.end(), "missing sibling 31170");

    const auto sink_site = std::pair{trigger.to->coord, trigger.to->pos};
    const auto driver_site = std::pair{trigger.from->coord, trigger.from->pos};
    auto *owner = pnr::route_detail::movingSourcePlacementOwner(trigger.from);
    require(owner && owner->makeName(FULL_NAME_LIMIT).ends_with("$31174"),
            "expected LUT 31174 to drive generated passthrough 2492");
    const auto owner_site = std::pair{owner->coord, owner->pos};
    if (hold_driver)
    {
        trigger.from->outline.fixed = true;
        owner->outline.fixed = true;
    }
    const UnstartedInputs sink_pending(router, *trigger.to, router.route_todo);
    const UnstartedInputs sibling_pending(router, **sibling, router.route_todo);
    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool routed = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(routed) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving failed to finish 31171/I2 and its recursive connections: " + reason);
    if (hold_driver)
    {
        require(std::pair{owner->coord, owner->pos} == owner_site,
                "the constrained Landing case moved driver LUT 31174");
        require(std::pair{trigger.from->coord, trigger.from->pos} == driver_site,
                "the constrained Landing case moved passthrough 2492");
        require(std::pair{trigger.to->coord, trigger.to->pos} != sink_site,
                "the constrained Landing case must relocate sink 31171");
    }
    rtl::Inst *sinks[]{trigger.to, *sibling};
    for (auto *sink : sinks)
    {
        const auto &unstarted = sink == trigger.to ? sink_pending : sibling_pending;
        const auto inputs = router.movingInputTasks(*sink, trigger.net);
        for (const auto *pin : {"I0", "I1", "I2", "I3"})
            require(std::ranges::any_of(inputs, [&](const Task &input)
            {
                return input.to == sink && input.to_port == pin &&
                       (router.routeTaskIsComplete(input) || unstarted.unchanged(input));
            }), "lost or unfinished input " + sink->makeName(FULL_NAME_LIMIT) + "/" + pin);
    }
}
// Require all inputs on relocated cells and preserve untouched requests on stationary cells.
// Called by case8111() with the captured placement and with the driver held.
// Each input has an independent binding and must reach the current placement of the correct cell.

void case8111()
{
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    const auto &task = checkpoint.trigger;
    const auto before = std::tuple{task.from->coord, task.from->pos, task.to->coord, task.to->pos};
    {
        pnr::MovingRollback attempt;
        checkConstrainedInputLandings(checkpoint, false);
        attempt.restore();
    }
    require(std::tuple{task.from->coord, task.from->pos, task.to->coord, task.to->pos} == before &&
            !checkpoint.tech.route.routeTaskIsComplete(task), "rollback did not restore the original request");
    checkConstrainedInputLandings(checkpoint, true);
}
// Keep the original checkpoint and exercise constrained sink placement even when an output can move.
// Called by runRoutingEngineRegression() for 8.111_moving_checks_constrained_input_landings_first.
} // namespace routing_engines
