#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <algorithm>
#include <filesystem>
#include <string_view>

namespace routing_engines
{
void case8117()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$1805") &&
                trigger.from_port == "O" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28587") &&
                trigger.to_port == "I0" && !router.routeTaskIsComplete(trigger),
            "expected the unfinished Fanout from 1805/O to 28587/I0");

    const auto find_cell = [&](std::string_view suffix)
    {
        const auto found = std::ranges::find_if(checkpoint.insts, [&](auto *cell)
        {
            return cell && cell->makeName(FULL_NAME_LIMIT).ends_with(suffix);
        });
        require(found != checkpoint.insts.end() && (*found)->tile.peer, "missing placed cell");
        return *found;
    };
    // Find the two sinks reached by the recursive move.
    // Called by case8117() before routing the captured request.
    // Instance names are strings and cannot be matched by a Crossbar mask.
    auto *held = find_cell("$28579");
    auto *sibling = find_cell("$29112");
    auto *original_tile = sibling->tile.peer;
    const auto original_slot = sibling->pos;

    startMovingStageTimers(router);
    std::string reason;
    const bool completed = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(completed && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving failed to connect 28587/I0: " + reason);
    const auto connected = [&](rtl::Inst *sink, std::string_view driver)
    {
        const auto inputs = router.movingInputTasks(*sink);
        return std::ranges::any_of(inputs, [&](const auto &input)
        {
            return input.to == sink && input.to_port == "I1" && input.from &&
                   input.from->makeName(FULL_NAME_LIMIT).ends_with(driver) && router.routeTaskIsComplete(input);
        });
    };
    // Check the complete I1 binding after all recursive calls have returned.
    // Called by case8117() for the held input and subsequent Fanout.
    // Each binding has its own endpoint identity and route.
    require(connected(held, "$1806"), "Moving left 1806/O to 28579/I1 disconnected");
    require(connected(sibling, "$12646"), "Moving left 12646/Q to 29112/I1 disconnected");
    require(sibling->tile.peer == original_tile && sibling->pos == original_slot,
            "Moving displaced 29112 despite a route from the moved driver");
}
// Retry Grounding after a refused Takeoff without displacing a later Fanout sink.
// Called by runRoutingEngineRegression() for 8.117_moving_tries_another_grounding_after_takeoff_refusal.
} // namespace routing_engines
