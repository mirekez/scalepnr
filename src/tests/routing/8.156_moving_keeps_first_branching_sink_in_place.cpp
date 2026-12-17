#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RoutePreemption.h"

#include <filesystem>
#include <vector>

namespace routing_engines
{
void case8156()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$12228") &&
            trigger.from_port == "Q" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28065") &&
            trigger.to_port == "I1" && !router.routeTaskIsComplete(trigger), "expected 12228/Q to 28065/I1");

    std::vector<Task> outputs, branches;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
        {
            if (!binding.from || !binding.to || binding.from_port != "O")
                continue;
            if (binding.from == trigger.to)
                outputs.push_back({binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name});
            if (binding.from->makeName(FULL_NAME_LIMIT).ends_with("$28070"))
                branches.push_back({binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name});
        }
    require(outputs.size() == 3 && branches.size() == 2, "expected three outputs from 28065 and two from 28070");
    const auto *sink = branches.front().from;
    const auto initial = std::pair{sink->tile.peer, sink->pos};
    require(std::ranges::find(outputs, sink, &Task::to) != outputs.end(), "28070 is not a sink of 28065");
    for (const auto &output : outputs)
        require(router.routeTaskIsComplete(output), "missing an original branch of 28065");
    for (const auto &branch : branches)
        require(router.routeTaskIsComplete(branch), "missing an original branch of 28070");

    startMovingStageTimers(router);
    std::string reason;
    const bool connected = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(connected && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            "Moving did not finish 12228/Q to 28065/I1. " + reason);
    require(initial == std::pair{sink->tile.peer, sink->pos}, "Moving needlessly displaced 28070");
    for (auto &output : outputs)
    {
        router.canonicalizeRouteTaskSource(output);
        require(router.routeTaskIsComplete(output), "lost a branch of 28065");
        const auto *route = pnr::findBoundRoute(output.net, output.from, output.to,
                                                output.from_port, output.to_port, output.net_name);
        require(route, "missing output binding after Moving");
        const auto path = traceToDriver(*route);
        require(fpga::isRouteComplete(path), "an output fork lost its driver");
        if (output.to->makeName(FULL_NAME_LIMIT).ends_with("$28063"))
            require(fpga::routeUsesNode(path, *checkpoint.device.getTile(62, 84), fpga::CB_NODE_DST,
                                        3843, false, false), "lost the retained branch to 28063");
    }
    for (const auto &branch : branches)
        require(router.routeTaskIsComplete(branch), "lost a branch of 28070");
}
// Preserve a two-branch sink while reconnecting the three outputs of a moved cell.
// Called by runRoutingEngineRegression() for 8.156_moving_keeps_first_branching_sink_in_place.
// The route bindings distinguish separate sinks on the same Tile and require individual checks.
} // namespace routing_engines
