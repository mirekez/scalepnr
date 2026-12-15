#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <filesystem>
#include <utility>
#include <vector>

namespace routing_engines
{
void case8164()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &task = checkpoint.trigger;
    require(router.moving_trunks_stage && task.from && task.from->makeName(FULL_NAME_LIMIT).ends_with("$31388") &&
            task.from_port == "O" && task.from->coord == Coord{33, 86} &&
            task.to && task.to->makeName(FULL_NAME_LIMIT).ends_with("$31385") &&
            task.to_port == "I5" && task.to->coord == Coord{33, 80} && !task.to->pnr_completed &&
            !router.routeTaskIsComplete(task), "expected 31388/O to 31385/I5 in the active placement group");

    const auto inputs = router.movingInputTasks(*task.to);
    require(inputs.size() == 6, "expected six inputs on 31385");
    std::vector<std::pair<Coord, int>> sites;
    for (const auto &input : inputs)
    {
        require(input.from && input.from->tile.peer, "missing input driver");
        sites.emplace_back(input.from->coord, input.from->pos);
    }

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, task, true);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(task, nullptr, &reason);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(task),
            "Moving failed to finish 31385/I5. " + reason);
    for (size_t i = 0; i < inputs.size(); ++i)
    {
        const auto &input = inputs[i];
        require(sites[i] == std::pair{input.from->coord, input.from->pos},
                "displaced driver of 31385/" + input.to_port);
        require(router.routeTaskIsComplete(input), "unfinished input on 31385/" + input.to_port);
    }
    size_t outputs = 0;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
            if (binding.from == task.to && binding.from_port == "O" && binding.to)
            {
                Task output{binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name};
                require(router.routeTaskIsComplete(output), "unfinished output of 31385");
                ++outputs;
            }
    require(outputs == 2, "expected both outputs of 31385");
}
// Check forward sink placement after a refused Grounding replacement in the active group.
// Called by runRoutingEngineRegression() for 8.164_moving_traces_forward_after_grounding_refusal.
} // namespace routing_engines
