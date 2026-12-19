#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "UnstartedInputs.h"

#include <algorithm>
#include <filesystem>

namespace routing_engines
{
void case8168()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(router.moving_trunks_stage && trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$13619") &&
            trigger.from_port == "Q" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$31398") &&
            trigger.to_port == "I4" && !router.routeTaskIsComplete(trigger), "expected 13619/Q to 31398/I4");
    const auto input = [&](rtl::Inst &cell, std::string_view port)
    {
        const auto inputs = router.movingInputTasks(cell);
        const auto found = std::ranges::find(inputs, port, &Task::to_port);
        require(found != inputs.end() && found->from, "missing input on " + std::string(port));
        return *found;
    };
    // Look up a current connection even when packing has changed its physical source.
    // Called by case8168() before and after moving the feedback pair.
    // Each port has a separate route binding.

    const auto load = std::ranges::find_if(checkpoint.insts, [&](auto *cell)
    {
        return cell && cell->makeName(FULL_NAME_LIMIT).ends_with("$31400");
    });
    require(load != checkpoint.insts.end(), "missing routed load 31400");
    const auto branch = input(**load, "I2");
    const auto feedback = input(*trigger.from, "D");
    require(branch.from == trigger.from && router.routeTaskIsComplete(branch), "expected a branch to 31400/I2");
    require(feedback.from == trigger.to && !router.routeTaskIsComplete(feedback), "expected unfinished 13619/D");

    const UnstartedInputs unstarted(router, *trigger.to, router.fanout_route_todo);
    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving did not finish 31398/I4. " + reason);
    require(router.routeTaskIsComplete(input(**load, "I2")), "lost the existing branch to 31400/I2");
    const auto data = input(*trigger.from, "D");
    require(pnr::route_detail::movingSourcePlacementOwner(data.from) == trigger.to &&
                router.routeTaskIsComplete(data), "missing feedback from 31398 to 13619/D");
    for (const auto port : {"CE", "R"})
        require(router.routeTaskIsComplete(input(*trigger.from, port)), "unfinished control on " + std::string(port));
    const auto inputs = router.movingInputTasks(*trigger.to);
    require(inputs.size() == 5, "expected five inputs on 31398");
    for (const auto &task : inputs)
        require(router.routeTaskIsComplete(task) || unstarted.unchanged(task),
                "lost or unfinished input of 31398 on " + task.to_port);
}
// Finish the feedback pair and preserve its branch and any unstarted inputs at the fixed sink.
// Called by runRoutingEngineRegression() for 8.168_moving_reconnects_blocked_feedback_input.
// The controls, data and branch use independent bindings and can fail separately.
} // namespace routing_engines
