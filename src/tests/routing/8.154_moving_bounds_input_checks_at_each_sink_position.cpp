#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <filesystem>

namespace routing_engines
{
void case8154()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(router.moving_trunks_stage && trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$11487") &&
            trigger.from_port == "Q" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$31005") &&
            trigger.to_port == "I2" && !router.routeTaskIsComplete(trigger), "expected 11487/Q to 31005/I2");

    Task output;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
            if (binding.from == trigger.to && binding.from_port == "O" && binding.to && binding.to_port == "I0" &&
                binding.to->makeName(FULL_NAME_LIMIT).ends_with("$31001"))
                output = Task{binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name};
    require(output.to && router.routeTaskIsComplete(output), "expected 31005/O to 31001/I0 before Moving");

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving could not finish 11487/Q to 31005/I2. " + reason);
    const auto inputs = router.movingInputTasks(*trigger.to, trigger.net);
    for (const auto port : {"I0", "I3"})
    {
        const auto input = std::ranges::find(inputs, port, &Task::to_port);
        require(input != inputs.end() && router.routeTaskIsComplete(*input),
                std::string("unfinished input of 31005 on ") + port);
    }
    router.canonicalizeRouteTaskSource(output);
    require(router.routeTaskIsComplete(output), "lost the original output of 31005");
}
// Finish the trunk and restore the sink's other placed inputs and its original output.
// Called by runRoutingEngineRegression() for 8.154_moving_bounds_input_checks_at_each_sink_position.
// Logical bindings and their route storage have to be checked separately from Crossbar occupancy.
} // namespace routing_engines
