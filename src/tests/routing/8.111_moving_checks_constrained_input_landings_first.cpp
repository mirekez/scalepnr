#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "UnstartedInputs.h"

#include <algorithm>
#include <filesystem>

namespace routing_engines
{
void case8111()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$2492") &&
                trigger.from_port == "O" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$31171") &&
                trigger.to_port == "I2" && !router.routeTaskIsComplete(trigger),
            "expected the unfinished Moving Trunk to 31171/I2");
    const auto sibling = std::ranges::find_if(checkpoint.insts, [](auto *cell)
    {
        return cell && cell->makeName(FULL_NAME_LIMIT).ends_with("$31170");
    });
    require(sibling != checkpoint.insts.end(), "missing sibling 31170");

    const UnstartedInputs unstarted(router, **sibling, router.route_todo);
    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool routed = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(routed) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving failed to finish 31171/I2 and its recursive connections: " + reason);
    rtl::Inst *sinks[]{trigger.to, *sibling};
    for (auto *sink : sinks)
    {
        const auto inputs = router.movingInputTasks(*sink, trigger.net);
        for (const auto *pin : {"I0", "I1", "I2", "I3"})
            require(std::ranges::any_of(inputs, [&](const Task &input)
            {
                return input.to == sink && input.to_port == pin &&
                       (router.routeTaskIsComplete(input) || unstarted.unchanged(input));
            }), "lost or unfinished input " + sink->makeName(FULL_NAME_LIMIT) + "/" + pin);
    }
}
// Finish the moved cell and preserve the fixed sibling's active input and unstarted Trunks.
// Called by runRoutingEngineRegression() for 8.111_moving_checks_constrained_input_landings_first.
// Each input has an independent binding and must reach the current placement of the correct cell.
} // namespace routing_engines
