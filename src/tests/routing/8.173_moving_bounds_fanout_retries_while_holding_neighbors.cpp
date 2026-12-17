#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "TraceRouteCommon.h"

#include <filesystem>
#include <vector>

namespace routing_engines
{
void case8173()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    using pnr::route_detail::moving_trace_budget;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$12645") &&
            trigger.from_port == "Q" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$31415") &&
            trigger.to_port == "I0" && !router.routeTaskIsComplete(trigger), "expected 12645/Q to 31415/I0");

    std::vector<Task> branches;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
        {
            if (!binding.from || !binding.to || binding.from_port != "O")
                continue;
            const auto name = binding.from->makeName(FULL_NAME_LIMIT);
            if (name.ends_with("$2376") || name.ends_with("$2379"))
                branches.push_back({binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name});
        }
    require(branches.size() == 3, "expected the three displaced branches through 2379 and 2376");
    for (const auto &branch : branches)
        require(router.routeTaskIsComplete(branch), "missing original branch to " + branch.to_port);

    startMovingStageTimers(router);
    const auto before = work(Engine::moving_destination);
    std::string reason;
    const bool connected = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    const auto expanded = work(Engine::moving_destination) - before;
    require(connected && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            "Moving did not finish 12645/Q to 31415/I0. " + reason);
    for (auto &branch : branches)
    {
        router.canonicalizeRouteTaskSource(branch);
        require(router.routeTaskIsComplete(branch), "lost a connection from the displaced output");
    }
    require(expanded <= 16 * moving_trace_budget, "excessive Moving work with neighbors held " + std::to_string(expanded));
}
// Reconnect two packed outputs without repeating an unrestricted Fanout search at every held sink.
// Called by runRoutingEngineRegression() for 8.173_moving_bounds_fanout_retries_while_holding_neighbors.
// The two physical outputs have three independent bindings in the captured design.
} // namespace routing_engines
