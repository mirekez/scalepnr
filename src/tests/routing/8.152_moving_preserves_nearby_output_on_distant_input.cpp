#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <filesystem>
#include <vector>

namespace routing_engines
{
void case8152()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$11786") &&
            trigger.from_port == "Q" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$31041") &&
            trigger.to_port == "I1" && !router.routeTaskIsComplete(trigger), "expected 11786/Q to 31041/I1");

    std::vector<Task> inputs;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
            if (binding.from && binding.to && binding.to->makeName(FULL_NAME_LIMIT).ends_with("$31040"))
                inputs.push_back({binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name});
    require(inputs.size() == 4, "expected four routed inputs at 31040");
    require(std::ranges::any_of(inputs, [&](const Task &input)
    {
        return input.from == trigger.to && input.from_port == "O" && input.to_port == "I3";
    }), "missing 31041/O to 31040/I3");
    // Identify the branch that a distant placement would have to reconnect.
    // Called by case8152() while checking the captured placement.
    const auto *sink = inputs.front().to;
    const auto initial = std::pair{sink->tile.peer, sink->pos};
    for (const auto &input : inputs)
        require(router.routeTaskIsComplete(input), "missing original input of 31040");

    startMovingStageTimers(router);
    std::string reason;
    const bool connected = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(connected && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            "Moving did not finish 11786/Q to 31041/I1. " + reason);
    require(initial == std::pair{sink->tile.peer, sink->pos}, "Moving needlessly displaced 31040");
    for (auto &input : inputs)
    {
        router.canonicalizeRouteTaskSource(input);
        require(router.routeTaskIsComplete(input), "lost a routed input of 31040");
    }
}
// Reconnect a distant input and keep the adjacent output sink and its other three inputs in place.
// Called by runRoutingEngineRegression() for 8.152_moving_preserves_nearby_output_on_distant_input.
// Every input has a separate physical binding whose completion cannot be inferred from the Tile masks.
} // namespace routing_engines
