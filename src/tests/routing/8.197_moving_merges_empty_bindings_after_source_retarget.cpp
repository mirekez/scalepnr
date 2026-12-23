#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <filesystem>
#include <format>

namespace routing_engines
{
void case8197()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->coord == Coord{14, 88} && trigger.from_port == "O" &&
            trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$31363") &&
            trigger.to->coord == Coord{33, 87} && trigger.to_port == "I0" && trigger.net,
            "expected the original 31363/I0 placement");
    const auto lookup = [&]
    {
        return trigger.net->findRouteBinding(trigger.from, trigger.to, trigger.from_port,
                                             trigger.to_port, trigger.net_name);
    };
    // Identify the exact trigger without matching another sink of the same driver.
    // Called by case8197() before and after Moving.
    require(lookup().count == 2 && !router.routeTaskIsComplete(trigger),
            "expected two outstanding records for 31363/I0");
    std::vector<Task> complete;
    for (auto &net : checkpoint.module->nets)
        for (auto &binding : net.routes)
        {
            if (!binding.from || !binding.to || !binding.owner)
                continue;
            Task task{binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name};
            if (pnr::route_detail::sameRouteTask(task, trigger))
            {
                const auto *route = fpga::routeBindingStorage(binding);
                require(route && route->empty(), "expected both trigger records to be empty");
            }
            if (router.routeTaskIsComplete(task))
                complete.push_back(std::move(task));
        }
    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest active(router, trigger, true);
    std::string reason;
    const bool moved = active.finish(router.routeWithSinkMoving(trigger, nullptr, &reason, false));
    router.canonicalizeRouteTaskSource(trigger);
    require(moved && trigger.to->coord != Coord{33, 87} && trigger.from->coord == Coord{14, 88} &&
            lookup().count == 1 && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            std::format("failed to finish one physical input for 31363/I0 ({})", reason));
    for (auto &task : complete)
    {
        router.canonicalizeRouteTaskSource(task);
        require(router.routeTaskIsComplete(task), std::format("Moving disconnected {}", task.net_name));
    }
}
// Replay a sink move that used to reconnect a pin already occupied by the same connection.
// Called by runRoutingEngineRegression() for 8.197_moving_merges_empty_bindings_after_source_retarget.
} // namespace routing_engines
