#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RoutePreemption.h"

#include <filesystem>
#include <vector>

namespace routing_engines
{
void case8151()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$12227") &&
            trigger.from_port == "Q" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28071") &&
            trigger.to_port == "I1" && !router.routeTaskIsComplete(trigger), "expected 12227/Q to 28071/I1");

    std::vector<Task> packed, branches;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
        {
            if (!binding.from || !binding.to || binding.from_port != "O")
                continue;
            const auto name = binding.from->makeName(FULL_NAME_LIMIT);
            if (name.ends_with("$scalepnr_passthrough$39"))
                packed.push_back({binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name});
            else if (name.ends_with("$28069"))
                branches.push_back({binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name});
        }
    require(packed.size() == 2 && branches.size() == 68, "expected two packed outputs and 68 downstream routes");
    const auto initial = std::pair{branches.front().from->tile.peer, branches.front().from->pos};
    for (const auto &task : branches)
        require(router.routeTaskIsComplete(task), "missing original output on 28069");

    startMovingStageTimers(router);
    std::string reason;
    const bool connected = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(connected && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            "Moving did not finish 12227/Q to 28071/I1. " + reason);
    const auto inputs = router.movingInputTasks(*trigger.to);
    const auto remote = std::ranges::find_if(inputs, [](const Task &input)
    {
        return input.to_port == "I0" && input.from && input.from->makeName(FULL_NAME_LIMIT).ends_with("$12226");
    });
    // Find the remote input that must reconnect after the change of placement.
    // Called by case8151() once all recursive moves return.
    require(remote != inputs.end() && router.routeTaskIsComplete(*remote), "lost 12226/Q to 28071/I0");
    require(initial == std::pair{branches.front().from->tile.peer, branches.front().from->pos},
            "Moving needlessly displaced 28069");
    for (auto &task : packed)
    {
        router.canonicalizeRouteTaskSource(task);
        require(router.routeTaskIsComplete(task), "lost a packed output of 28071");
        const auto *route = pnr::findBoundRoute(task.net, task.from, task.to,
                                                task.from_port, task.to_port, task.net_name);
        require(route, "missing output binding after Moving");
        const auto path = traceToDriver(*route);
        require(fpga::isRouteComplete(path), "an output fork lost its driver");
        if (task.to->makeName(FULL_NAME_LIMIT).ends_with("$28076"))
            require(fpga::routeUsesNode(path, *checkpoint.device.getTile(57, 81), fpga::CB_NODE_DST,
                                        3264, false, false), "lost the retained branch to 28076");
    }
    for (const auto &task : branches)
        require(router.routeTaskIsComplete(task), "lost a routed branch of 28069");
}
// Preserve the downstream driver and all 68 loads when the moved cell has another remote input.
// Called by runRoutingEngineRegression() for 8.151_moving_prioritizes_large_tree_with_remote_input.
} // namespace routing_engines
