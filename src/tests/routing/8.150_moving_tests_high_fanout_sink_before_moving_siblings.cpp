#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <filesystem>
#include <vector>

namespace routing_engines
{
void case8150()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$12223") &&
            trigger.from_port == "Q" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28039") &&
            trigger.to_port == "I1" && !router.routeTaskIsComplete(trigger), "expected 12223/Q to 28039/I1");

    struct Branch
    {
        Task task;
        Coord site;
        int slot;
    };
    std::vector<Branch> outputs;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
            if (binding.from == trigger.to && binding.from_port == "O" && binding.to)
            {
                Task task{binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name};
                require(router.routeTaskIsComplete(task), "missing an original branch of 28039");
                outputs.push_back({task, binding.to->coord, binding.to->pos});
            }
    require(outputs.size() == 4, "expected four routed outputs of 28039");

    startMovingStageTimers(router);
    std::string reason;
    const bool connected = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(connected && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            "Moving did not finish 12223/Q to 28039/I1. " + reason);
    for (auto &branch : outputs)
    {
        auto &task = branch.task;
        router.canonicalizeRouteTaskSource(task);
        require(router.routeTaskIsComplete(task), "lost an output of 28039");
        require(task.to->coord == branch.site && task.to->pos == branch.slot,
                "unnecessary downstream move at " + task.to->makeName(FULL_NAME_LIMIT));
    }
}
// Reconnect all four outputs of 28039 at their original sink placements within the outer deadline.
// Called by runRoutingEngineRegression() for 8.150_moving_tests_high_fanout_sink_before_moving_siblings.
// Each displaced branch has a separate physical route, destination Tile and placement slot.
} // namespace routing_engines
