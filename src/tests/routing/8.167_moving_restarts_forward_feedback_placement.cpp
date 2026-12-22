#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <algorithm>
#include <filesystem>
#include <utility>

namespace routing_engines
{
void case8167()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(router.moving_trunks_stage && trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$13593") &&
            trigger.from_port == "Q" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$37337") &&
            trigger.to_port == "I0" && !router.routeTaskIsComplete(trigger), "expected 13593/Q to 37337/I0");
    const auto input = [&](rtl::Inst &cell, std::string_view port)
    {
        const auto inputs = router.movingInputTasks(cell);
        const auto found = std::ranges::find(inputs, port, &Task::to_port);
        require(found != inputs.end() && found->from, "missing input on " + std::string(port));
        return *found;
    };
    // Resolve an input through its current physical binding.
    // Called by case8167() for the feedback path and the upstream chain.
    // The inputs have distinct pin names and driver bindings.

    const auto load = std::ranges::find_if(checkpoint.insts, [&](auto *cell)
    {
        return cell && cell->makeName(FULL_NAME_LIMIT).ends_with("$31334");
    });
    require(load != checkpoint.insts.end(), "missing load 31334");
    const auto branch = input(**load, "I1");
    require(branch.from == trigger.from && router.routeTaskIsComplete(branch), "expected the branch to 31334/I1");
    const auto feedback = input(*trigger.from, "D");
    const auto sibling = input(*trigger.to, "I3");
    const auto middle = input(*sibling.from, "I0");
    const auto upstream = input(*middle.from, "I0");
    require(feedback.from == trigger.to && upstream.from->makeName(FULL_NAME_LIMIT).ends_with("$31329"),
            "expected feedback from 37337 and the input chain from 31329");
    const auto site = std::pair{trigger.from->tile.peer, trigger.from->pos};
    const auto upstream_site = std::pair{upstream.from->tile.peer, upstream.from->pos};

    // Keep the original site's occupied arrival from bypassing the forward placement search.
    checkpoint.protectArrivalDrivers({32, 80}, {277});
    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving did not finish 37337/I0. " + reason);
    require(site == std::pair{trigger.from->tile.peer, trigger.from->pos} && router.routeTaskIsComplete(feedback),
            "Moving displaced the feedback driver or lost its input");
    require(upstream_site == std::pair{upstream.from->tile.peer, upstream.from->pos},
            "Moving displaced 31329 instead of restarting the forward trace");
    require(router.routeTaskIsComplete(branch), "lost the completed branch to 31334/I1");
    for (const auto *task : {&sibling, &middle, &upstream})
        require(router.routeTaskIsComplete(*task),
                std::format("unfinished connection {} to {}/{} upstream of 37337/I3 at ({},{})",
                            task->from->makeName(FULL_NAME_LIMIT), task->to->makeName(FULL_NAME_LIMIT),
                            task->to_port, trigger.to->coord.x, trigger.to->coord.y));
    for (const auto port : {"I0", "I1", "I3", "I4"})
        require(router.routeTaskIsComplete(input(*trigger.to, port)), "unfinished input of 37337 on " + std::string(port));
}
// Check that restarting a feedback branch avoids moving a distant input driver.
// Called by runRoutingEngineRegression() for 8.167_moving_restarts_forward_feedback_placement.
// Each input and feedback connection needs its own route completion check.
} // namespace routing_engines
