#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <filesystem>
#include <set>
#include <vector>

namespace routing_engines
{
void case8144()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$12228") &&
            trigger.from_port == "Q" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28072") &&
            trigger.to_port == "I2" && trigger.to->coord == Coord{61, 88} && !router.routeTaskIsComplete(trigger),
            "expected the captured Fanout from 12228/Q to 28072/I2");

    std::vector<Task> outputs;
    std::set<rtl::Inst *> sinks;
    rtl::Inst *nested_sink = nullptr;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
        {
            if (!binding.from || !binding.from->makeName(FULL_NAME_LIMIT).ends_with("$scalepnr_passthrough$55"))
                continue;
            require(binding.from_port == "O" && binding.to && sinks.insert(binding.to).second,
                    "expected distinct loads on the packed output");
            outputs.push_back({binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name});
            require(router.routeTaskIsComplete(outputs.back()), "missing an original output route");
            if (binding.to->makeName(FULL_NAME_LIMIT).ends_with("$30797") && binding.to_port == "I0")
                nested_sink = binding.to;
        }
    require(outputs.size() == 70 && nested_sink && nested_sink->coord == Coord{33, 88},
            "the original tree must include 30797/I0 and its 69 siblings");
    const int slot = nested_sink->pos;

    startMovingStageTimers(router);
    std::string reason;
    const bool complete = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(complete && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger) &&
            trigger.to->coord != Coord{61, 88}, "the move of 28072 failed. " + reason);
    require(nested_sink->coord == Coord{33, 88} && nested_sink->pos == slot,
            "rebuilding the tree needlessly displaced 30797");
    for (auto &task : outputs)
    {
        router.canonicalizeRouteTaskSource(task);
        const auto *route = pnr::findBoundRoute(task.net, task.from, task.to, task.from_port,
                                               task.to_port, task.net_name);
        require(router.routeTaskIsComplete(task) && route && !route->empty(),
                "missing output route to " + task.to->makeName(FULL_NAME_LIMIT));
        const auto path = traceToDriver(*route);
        require(path.front().endpoint().resource == task.from->coord && path.front().pos == task.from->pos &&
                path.back().endpoint().resource == task.to->coord && path.back().pos == task.to->pos,
                std::format("wrong route to {}. Expected ({},{})/{} to ({},{})/{} but found ({},{})/{} to ({},{})/{} "
                            "with {} stored fragments and {} on the full path",
                            task.to->makeName(FULL_NAME_LIMIT), task.from->coord.x, task.from->coord.y, task.from->pos,
                            task.to->coord.x, task.to->coord.y, task.to->pos,
                            path.front().endpoint().resource.x, path.front().endpoint().resource.y, path.front().pos,
                            path.back().endpoint().resource.x, path.back().endpoint().resource.y, path.back().pos,
                            route->size(), path.size()));
    }
}
// Rebuild every displaced output and keep the previously unreachable second load at its original site.
// Called by runRoutingEngineRegression() for 8.144_moving_rebuilds_seventy_outputs_from_central_sink.
// Each physical binding needs its own check because Moving may replace the packed output or relocate a sink.
} // namespace routing_engines
