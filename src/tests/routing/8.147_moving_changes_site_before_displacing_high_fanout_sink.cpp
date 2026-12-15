#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <filesystem>
#include <vector>

namespace routing_engines
{
void case8147()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$12227") &&
            trigger.from_port == "Q" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28042") &&
            trigger.to_port == "I0" && !router.routeTaskIsComplete(trigger), "expected 12227/Q to 28042/I0");

    std::vector<Task> displaced, downstream;
    rtl::Inst *sink = nullptr;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
        {
            if (!binding.from || !binding.to || binding.from_port != "O")
                continue;
            const auto name = binding.from->makeName(FULL_NAME_LIMIT);
            Task task{binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name};
            if (name.ends_with("$scalepnr_passthrough$29"))
            {
                displaced.push_back(task);
                if (binding.to->makeName(FULL_NAME_LIMIT).ends_with("$28037") && binding.to_port == "I1")
                    sink = binding.to;
            }
            else if (name.ends_with("$28037"))
                downstream.push_back(task);
        }
    require(sink && sink->coord == Coord{56, 83} && sink->pos == 7 && displaced.size() == 10 &&
            downstream.size() == 156, "expected ten packed outputs and the original tree at 28037");
    for (const auto &task : displaced)
        require(router.routeTaskIsComplete(task), "missing an original packed output");
    for (const auto &task : downstream)
        require(router.routeTaskIsComplete(task), "missing an original output of 28037");

    startMovingStageTimers(router);
    std::string reason;
    const bool connected = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(connected && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            "Moving did not finish 12227/Q to 28042/I0. " + reason);
    require(sink->coord == Coord{56, 83} && sink->pos == 7, "Moving needlessly displaced 28037");
    for (auto &task : displaced)
    {
        router.canonicalizeRouteTaskSource(task);
        require(router.routeTaskIsComplete(task), "lost a packed output while changing placement");
    }
    for (const auto &task : downstream)
        require(router.routeTaskIsComplete(task), "lost an output of 28037");
}
// Keep the large downstream tree in place and recover all displaced outputs within the connection limit.
// Called by runRoutingEngineRegression() for 8.147_moving_changes_site_before_displacing_high_fanout_sink.
// Route completion and source retargeting belong to individual bindings and cannot be checked with Tile masks.
} // namespace routing_engines
