#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <array>
#include <filesystem>

namespace routing_engines
{
void case8137()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$31437") &&
            trigger.from_port == "O" && trigger.from->coord == Coord{30, 84} &&
            trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$31440") &&
            trigger.to_port == "I0" && trigger.to->coord == trigger.from->coord &&
            router.moving_trunks_stage && !router.routeTaskIsComplete(trigger),
            "expected the blocked local trunk from 31437/O to 31440/I0");
    const auto original_slot = trigger.from->pos;
    const auto input = [&](rtl::Inst &cell, std::string_view port)
    {
        auto tasks = router.movingInputTasks(cell);
        const auto it = std::ranges::find(tasks, port, &Task::to_port);
        require(it != tasks.end() && router.routeTaskIsComplete(*it),
                "missing complete input " + cell.makeName(FULL_NAME_LIMIT) + "/" + std::string(port));
        return *it;
    };
    // Find a routed input and retain its physical binding for the final check.
    // Called by case8137() for the original driver and the final sink.
    // The logical port name identifies one of several independent route bindings.
    const std::array original{input(*trigger.from, "I4"), input(*trigger.from, "I5")};

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool routed = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(routed) && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            "Moving could not connect 31440/I0. " + reason);
    require(trigger.from->coord == Coord{30, 84} && trigger.from->pos == original_slot,
            "Moving displaced the driver despite a reachable sink placement");
    for (const auto &task : original)
        require(router.routeTaskIsComplete(task), "Moving lost a previously routed input of 31437");
    for (const auto *pin : {"I0", "I1", "I2", "I3", "I4"})
        input(*trigger.to, pin);
}
// Check a forward sink move that preserves a local trunk driver's completed inputs.
// Called by runRoutingEngineRegression() for 8.137_moving_preserves_inputs_of_local_trunk_driver.
// Each input must have an independently complete binding after the recursive move.
} // namespace routing_engines
