#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <algorithm>
#include <filesystem>
#include <utility>
#include <vector>

namespace routing_engines
{
void case8176()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(router.moving_trunks_stage && trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$13617") &&
            trigger.from_port == "Q" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$37369") &&
            trigger.to_port == "I0" && !router.routeTaskIsComplete(trigger), "expected 13617/Q to 37369/I0");
    const auto input = [&](rtl::Inst &cell, std::string_view port)
    {
        const auto inputs = router.movingInputTasks(cell);
        const auto found = std::ranges::find(inputs, port, &Task::to_port);
        require(found != inputs.end() && found->from, "missing input on " + std::string(port));
        return *found;
    };
    // Resolve an input through its current physical binding, including packed outputs.
    // Called by case8176() for the feedback driver and the relocated sink.
    // Each port has a different binding.

    const auto site = std::pair{trigger.from->tile.peer, trigger.from->pos};
    const auto original_sink = std::pair{trigger.to->tile.peer, trigger.to->pos};
    const auto feedback = input(*trigger.from, "D");
    require(!router.routeTaskIsComplete(feedback) && pnr::route_detail::movingSourcePlacementOwner(feedback.from) == trigger.to,
            "expected the missing return route to 13617/D");
    require(router.routeTaskIsComplete(input(*trigger.to, "I4")), "missing original route to 37369/I4");
    std::vector<Task> branches;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
            if (binding.from == trigger.from && binding.from_port == "Q" && binding.to)
                branches.push_back({binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name});
    require(branches.size() == 2, "expected two existing branches of 13617/Q");
    for (const auto &branch : branches)
        require(router.routeTaskIsComplete(branch), "incomplete original branch of 13617/Q");

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    // The fixed-site probe can reach I0 with overshoot 22. Exercise the sink
    // placement search directly so the test still checks feedback branch order.
    const bool connected = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving did not connect 13617/Q to 37369/I0. " + reason);
    require(site == std::pair{trigger.from->tile.peer, trigger.from->pos}, "displaced the feedback receiver");
    require(original_sink != std::pair{trigger.to->tile.peer, trigger.to->pos}, "expected 37369 to move");
    require(router.routeTaskIsComplete(input(*trigger.from, "D")), "missing return route to 13617/D");
    for (const auto port : {"I0", "I1", "I3", "I4"})
        require(router.routeTaskIsComplete(input(*trigger.to, port)), "unfinished input on " + std::string(port));
    for (const auto &branch : branches)
        require(router.routeTaskIsComplete(branch), "lost an existing branch of 13617/Q");
}
// Connect a feedback pair while keeping the receiver and its original branches in place.
// Called by runRoutingEngineRegression() for 8.176_moving_ranks_branches_for_unrouted_feedback.
// The original branches and each input have distinct physical bindings to check.
} // namespace routing_engines
