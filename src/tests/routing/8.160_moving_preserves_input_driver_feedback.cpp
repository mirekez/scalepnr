#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <algorithm>
#include <filesystem>
#include <utility>

namespace routing_engines
{
void case8160()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$12644") &&
            trigger.from_port == "Q" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$31414") &&
            trigger.to_port == "I1" && !router.routeTaskIsComplete(trigger), "expected 12644/Q to 31414/I1");
    const auto input_at = [&](rtl::Inst &cell, std::string_view port)
    {
        const auto inputs = router.movingInputTasks(cell);
        const auto found = std::ranges::find(inputs, port, &Task::to_port);
        require(found != inputs.end() && found->from, "missing input on " + std::string(port));
        return *found;
    };
    // Recover one physical input binding from the captured design.
    // Called by case8160() for the feedback path and its connection to the moved sink.
    // Port names identify individual connections with separate route bindings.
    auto *driver = input_at(*trigger.to, "I2").from;
    const auto data = input_at(*driver, "D");
    auto *logic = pnr::route_detail::movingSourcePlacementOwner(data.from);
    require(driver->makeName(FULL_NAME_LIMIT).ends_with("$13626") && logic &&
            logic->makeName(FULL_NAME_LIMIT).ends_with("$31412"), "expected 31412 to drive 13626/D");
    const auto feedback = input_at(*logic, "I4");
    require(feedback.from == driver && router.routeTaskIsComplete(feedback) && router.routeTaskIsComplete(data),
            "expected both sides of the feedback path to be connected");
    const auto driver_site = std::pair{driver->tile.peer, driver->pos};
    const auto logic_site = std::pair{logic->tile.peer, logic->pos};

    startMovingStageTimers(router);
    std::string reason;
    const bool connected = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(connected && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            "Moving did not finish 12644/Q to 31414/I1. " + reason);
    require(driver_site == std::pair{driver->tile.peer, driver->pos} &&
            logic_site == std::pair{logic->tile.peer, logic->pos}, "Moving displaced the feedback pair");
    require(router.routeTaskIsComplete(feedback) && router.routeTaskIsComplete(data), "lost the feedback path");
    const auto inputs = router.movingInputTasks(*trigger.to);
    require(inputs.size() == 6, "expected six inputs of 31414");
    for (const auto &input : inputs)
        require(router.routeTaskIsComplete(input), "unfinished input on " + input.to_port);
}
// Keep both ends of an existing feedback path fixed when a different sink site can connect.
// Called by runRoutingEngineRegression() for 8.160_moving_preserves_input_driver_feedback.
// Each input on the moved cell must be checked against its own physical route binding.
} // namespace routing_engines
