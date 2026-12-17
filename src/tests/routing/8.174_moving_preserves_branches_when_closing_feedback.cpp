#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <algorithm>
#include <filesystem>
#include <vector>

namespace routing_engines
{
void case8174()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(router.moving_trunks_stage && trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$31454") &&
            trigger.from_port == "O" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$13646") &&
            trigger.to_port == "D" && !router.routeTaskIsComplete(trigger), "expected 31454/O to 13646/D");
    const auto inputs = router.movingInputTasks(*trigger.from);
    const auto feedback = std::ranges::find(inputs, "I4", &Task::to_port);
    const auto shared = std::ranges::find(inputs, "I1", &Task::to_port);
    require(feedback != inputs.end() && feedback->from == trigger.to && router.routeTaskIsComplete(*feedback),
            "expected feedback from 13646 to 31454/I4");
    require(shared != inputs.end() && shared->from && shared->from->makeName(FULL_NAME_LIMIT).ends_with("$12663"),
            "expected 12663 on 31454/I1");
    std::vector<Task> branches;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
            if (binding.from == shared->from && binding.from_port == "Q" && binding.to)
                branches.push_back({binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name});
    require(branches.size() == 7, "expected seven routed branches of 12663");
    for (const auto &branch : branches)
        require(router.routeTaskIsComplete(branch), "incomplete captured branch of 12663");

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving did not connect 13646/D. " + reason);
    require(router.routeTaskIsComplete(*feedback), "lost the return connection to 31454/I4");
    for (auto &branch : branches)
    {
        router.canonicalizeRouteTaskSource(branch);
        require(router.routeTaskIsComplete(branch), "lost a branch of 12663");
    }
}
// Close a feedback pair and preserve the existing routes from the shared input driver.
// Called by runRoutingEngineRegression() for 8.174_moving_preserves_branches_when_closing_feedback.
// The shared driver has seven independent route bindings that must all survive.
} // namespace routing_engines
