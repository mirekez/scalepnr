#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <algorithm>
#include <filesystem>
#include <utility>

namespace routing_engines
{
void case8171()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(router.moving_trunks_stage && trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$30898") &&
            trigger.from_port == "O" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$30894") &&
            trigger.to_port == "I0" && !router.routeTaskIsComplete(trigger), "expected 30898/O to 30894/I0");
    const auto inputs = router.movingInputTasks(*trigger.from);
    const auto left = std::ranges::find(inputs, "I2", &Task::to_port);
    const auto right = std::ranges::find(inputs, "I3", &Task::to_port);
    require(inputs.size() == 2 && left != inputs.end() && left->from && right != inputs.end() && right->from &&
                left->from->makeName(FULL_NAME_LIMIT).ends_with("$11478") &&
                right->from->makeName(FULL_NAME_LIMIT).ends_with("$11292"), "expected two active inputs of 30898");
    const auto left_site = std::pair{left->from->tile.peer, left->from->pos};
    const auto right_site = std::pair{right->from->tile.peer, right->from->pos};
    const auto sink_inputs = router.movingInputTasks(*trigger.to);
    require(sink_inputs.size() == 4, "expected four active inputs of 30894");

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving did not connect 30894/I0. " + reason);
    require(left_site == std::pair{left->from->tile.peer, left->from->pos} &&
                right_site == std::pair{right->from->tile.peer, right->from->pos},
            "Moving displaced a source of 30898");
    for (const auto &input : inputs)
        require(router.routeTaskIsComplete(input), "unfinished driver input on " + input.to_port);
    for (const auto &input : sink_inputs)
        require(router.routeTaskIsComplete(input), "unfinished sink input on " + input.to_port);
}
// Reconnect a driver near its sink without displacing either upstream source.
// Called by runRoutingEngineRegression() for 8.171_moving_bounds_driver_sites_by_its_input_sources.
// The two driver inputs and four sink inputs have independent route bindings.
} // namespace routing_engines
