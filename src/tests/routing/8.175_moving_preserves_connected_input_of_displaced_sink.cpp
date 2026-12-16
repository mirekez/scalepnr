#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <algorithm>
#include <filesystem>
#include <vector>

namespace routing_engines
{
void case8175()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$13606") &&
            trigger.from_port == "Q" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28655") &&
            trigger.to_port == "I1" && !router.routeTaskIsComplete(trigger), "expected 13606/Q to 28655/I1");

    const auto inputs = router.movingInputTasks(*trigger.to);
    const auto linked = std::ranges::find(inputs, "I2", &Task::to_port);
    require(linked != inputs.end() && linked->from && linked->from->makeName(FULL_NAME_LIMIT).ends_with("$28656") &&
            router.routeTaskIsComplete(*linked), "expected the existing branch from 28656");
    const auto upstream = router.movingInputTasks(*linked->from);
    require(upstream.size() == 5, "expected five live inputs on 28656");
    std::vector<Task> branches;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
            if (binding.from && binding.to && binding.from_port == "Q" &&
                binding.from->makeName(FULL_NAME_LIMIT).ends_with("$12624"))
                branches.push_back({binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name});
    require(branches.size() == 11, "expected eleven original branches of 12624");
    for (const auto &branch : branches)
        require(router.routeTaskIsComplete(branch), "incomplete branch before Moving");

    startMovingStageTimers(router);
    std::string reason;
    const bool connected = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(connected && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            "Moving did not finish 13606/Q to 28655/I1. " + reason);
    require(router.routeTaskIsComplete(*linked), "lost 28655/I2");
    for (const auto &input : upstream)
        require(router.routeTaskIsComplete(input), "lost 28656/" + input.to_port);
    for (auto &branch : branches)
    {
        router.canonicalizeRouteTaskSource(branch);
        require(router.routeTaskIsComplete(branch), "lost a branch of 12624");
    }
}
// Complete the sink relocation and retain the upstream routes affected by its connected input.
// Called by runRoutingEngineRegression() for 8.175_moving_preserves_connected_input_of_displaced_sink.
// Each input and each upstream branch has a separate binding to validate.
} // namespace routing_engines
