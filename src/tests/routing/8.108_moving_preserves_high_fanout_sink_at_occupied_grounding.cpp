#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <algorithm>
#include <filesystem>
#include <optional>

namespace routing_engines
{
void case8108()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    auto *sink = trigger.to;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$28038") &&
                trigger.from_port == "O" && sink && sink->makeName(FULL_NAME_LIMIT).ends_with("$28037") &&
                trigger.to_port == "I0" && !router.routeTaskIsComplete(trigger),
            "expected the displaced Fanout from 28038/O to 28037/I0");
    const auto *original_tile = sink->tile.peer;
    const auto original_slot = sink->pos;
    std::optional<Task> parent;
    std::vector<Task> fanouts;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
        {
            if (binding.from == trigger.from && binding.to &&
                binding.to->makeName(FULL_NAME_LIMIT).ends_with("$37407") && binding.to_port == "I1")
                parent = Task{binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name};
            if (binding.from == sink && binding.from_port == "O")
            {
                Task output{sink, binding.to, &net, binding.from_port, binding.to_port, binding.route_name};
                require(router.routeTaskIsComplete(output), "incomplete original output on 28037");
                fanouts.push_back(output);
            }
        }
    require(parent && router.routeTaskIsComplete(*parent), "missing enclosing route to 37407/I1");
    require(fanouts.size() == 146, "expected 146 routed outputs on 28037");

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest enclosing(router, *parent, true);
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::vector<Task> outputs{trigger};
    std::string reason;
    const bool completed = router.rerouteMovedOutputs(outputs, &reason, failure);
    require(enclosing.finish(completed) && !router.routeStageSearchCancelled(),
            "Moving failed to reconnect 28037/I0: " + reason);
    require(sink->tile.peer == original_tile && sink->pos == original_slot,
            "Moving displaced the high fanout sink instead of proving its Grounding");
    require(router.routeTaskIsComplete(*parent) && router.routeTaskIsComplete(trigger),
            "the driver lost its enclosing route or its displaced Fanout");
    for (const auto &output : fanouts)
        require(router.routeTaskIsComplete(output), "Moving lost a previously routed output of 28037");
}
// Reconnect an occupied input without moving its sink or losing any of that sink's routed outputs.
// Called by runRoutingEngineRegression() for 8.108_moving_preserves_high_fanout_sink_at_occupied_grounding.
// Each stored path has a distinct binding and must still reach its original endpoint after Moving.
} // namespace routing_engines
