#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <filesystem>
#include <optional>

namespace routing_engines
{
void case8110()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    auto *sink = trigger.to;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$31460") &&
                trigger.from_port == "O" && sink && sink->makeName(FULL_NAME_LIMIT).ends_with("$31462") &&
                trigger.to_port == "I0" && !router.routeTaskIsComplete(trigger),
            "expected the displaced Fanout from 31460/O to 31462/I0");
    const auto *original_tile = sink->tile.peer;
    const auto original_slot = sink->pos;
    require(sink->coord == Coord{56, 91} && original_slot == 7, "unexpected original placement of 31462");
    std::optional<Task> parent, downstream;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
        {
            if (binding.from == trigger.from && binding.to && binding.to_port == "I2" &&
                binding.to->makeName(FULL_NAME_LIMIT).ends_with("$37409"))
                parent = Task{binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name};
            if (binding.from == sink && binding.from_port == "O")
            {
                require(!downstream && binding.to && binding.to_port == "I0" &&
                            binding.to->makeName(FULL_NAME_LIMIT).ends_with("$31464"),
                        "expected only the routed output of 31462 to 31464/I0");
                downstream = Task{sink, binding.to, &net, binding.from_port, binding.to_port, binding.route_name};
            }
        }
    require(parent && router.routeTaskIsComplete(*parent), "missing enclosing route to 37409/I2");
    require(downstream && router.routeTaskIsComplete(*downstream), "missing original route to 31464/I0");

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest enclosing(router, *parent, true);
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::vector<Task> outputs{trigger};
    std::string reason;
    const bool completed = router.rerouteMovedOutputs(outputs, &reason, failure);
    require(enclosing.finish(completed) && !router.routeStageSearchCancelled(),
            "Moving failed to reconnect 31462/I0: " + reason);
    require(sink->tile.peer == original_tile && sink->pos == original_slot,
            "Moving displaced the sink instead of proving its Grounding");
    require(router.routeTaskIsComplete(*parent) && router.routeTaskIsComplete(trigger),
            "the driver lost its enclosing route or its displaced Fanout");
    require(router.routeTaskIsComplete(*downstream), "Moving lost the original route to 31464/I0");
}
// Reconnect 31462/I0 in place while preserving the only routed fanout from 31462/O.
// Called by runRoutingEngineRegression() for 8.110_moving_preserves_single_routed_output_at_occupied_grounding.
// The enclosing route and the downstream connection have separate net bindings and physical paths.
} // namespace routing_engines
