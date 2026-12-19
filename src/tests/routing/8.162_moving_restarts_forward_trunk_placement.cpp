#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "UnstartedInputs.h"

#include <algorithm>
#include <filesystem>
#include <utility>
#include <vector>

namespace routing_engines
{
void case8162()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(router.moving_trunks_stage && trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$15121") &&
            trigger.from_port == "Q" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28352") &&
            trigger.to_port == "I2" && !router.routeTaskIsComplete(trigger), "expected 15121/Q to 28352/I2");

    const auto original_site = trigger.to->coord;
    const auto inputs = router.movingInputTasks(*trigger.to);
    const auto shared = std::ranges::find(inputs, "I5", &Task::to_port);
    require(shared != inputs.end() && shared->from && shared->from->makeName(FULL_NAME_LIMIT).ends_with("$12524") &&
            shared->net && shared->from_port == "Q", "missing the shared driver of 28352/I5");
    const auto *driver = shared->from;
    const auto site = std::pair{driver->tile.peer, driver->pos};
    std::vector<Task> branches;
    for (const auto &binding : shared->net->routes)
    {
        if (binding.from != driver || binding.from_port != "Q" || binding.to == trigger.to)
            continue;
        Task branch{binding.from, binding.to, shared->net, binding.from_port, binding.to_port, binding.route_name};
        if (router.routeTaskIsComplete(branch))
            branches.push_back(branch);
    }
    require(branches.size() >= 64, "expected the captured tree of 12524/Q");

    const UnstartedInputs unstarted(router, *trigger.to, router.route_todo);
    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving did not finish 28352/I2. " + reason);
    require(site == std::pair{driver->tile.peer, driver->pos}, "Moving displaced 12524 instead of retrying sink sites");
    const auto final_inputs = router.movingInputTasks(*trigger.to);
    require(final_inputs.size() == 6, "expected all six inputs on 28352");
    for (const auto &input : final_inputs)
        require(router.routeTaskIsComplete(input) || unstarted.unchanged(input),
                std::format("unfinished input of 28352 on {} after ({},{}) to ({},{})",
                            input.to_port, original_site.x, original_site.y, trigger.to->coord.x, trigger.to->coord.y));
    for (const auto &branch : branches)
        require(router.routeTaskIsComplete(branch), "lost a completed output branch of 12524/Q");
}
// Check all six inputs and preserve the shared driver and branches even if the sink stays fixed.
// Called by runRoutingEngineRegression() for 8.162_moving_restarts_forward_trunk_placement.
// Connections have separate physical route bindings whose completion must be checked individually.
} // namespace routing_engines
