#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <filesystem>
#include <utility>
#include <vector>

namespace routing_engines
{
void case8177()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(router.moving_trunks_stage && trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$31366") &&
            trigger.from_port == "O" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$31370") &&
            trigger.to_port == "I3" && !router.routeTaskIsComplete(trigger), "expected 31366/O to 31370/I3");
    const auto inputs = router.movingInputTasks(*trigger.from);
    require(inputs.size() == 2, "expected two upstream sources");
    const auto driver_site = std::pair{trigger.from->tile.peer, trigger.from->pos};
    std::vector<Task> branches;
    for (const auto &input : inputs)
    {
        require(input.from && !router.routeTaskIsComplete(input), "expected an unrouted input of 31366");
        const auto first = branches.size();
        for (auto &net : checkpoint.module->nets)
            for (const auto &binding : net.routes)
                if (binding.from == input.from && binding.from_port == input.from_port && binding.to)
                    branches.push_back({binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name});
        require(branches.size() > first, "expected a routed tree for each upstream source");
    }
    require(branches.size() == 10, "expected nine branches of 12623 and one of 13605");
    for (const auto &branch : branches)
        require(router.routeTaskIsComplete(branch), "incomplete upstream branch before Moving");

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving did not finish 31366/O to 31370/I3. " + reason);
    require(driver_site == std::pair{trigger.from->tile.peer, trigger.from->pos}, "displaced 31366");
    const auto sink_inputs = router.movingInputTasks(*trigger.to);
    require(sink_inputs.size() == 4, "expected four inputs on 31370");
    for (const auto &input : sink_inputs)
        require(router.routeTaskIsComplete(input), "lost 31370/" + input.to_port);
    for (const auto &branch : branches)
        require(router.routeTaskIsComplete(branch), "lost an upstream branch");
}
// Connect a distant sink without relocating the driver fed by two existing route trees.
// Called by runRoutingEngineRegression() for 8.177_moving_preserves_trees_feeding_a_distant_driver.
// The existing tree bindings and new sink inputs each have independent routing state.
} // namespace routing_engines
