#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <algorithm>
#include <filesystem>
#include <string_view>

namespace routing_engines
{
void case8114()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$28490") &&
                trigger.from_port == "O" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28688") &&
                trigger.to_port == "I3" && !router.routeTaskIsComplete(trigger),
            "expected the unfinished Fanout from 28490/O to 28688/I3");
    const auto find_member = [&](std::string_view suffix)
    {
        const auto member = std::ranges::find_if(checkpoint.insts, [&](auto *cell)
        {
            return cell && cell->makeName(FULL_NAME_LIMIT).ends_with(suffix);
        });
        require(member != checkpoint.insts.end() && (*member)->tile.peer, "missing packed input driver");
        return *member;
    };
    // Locate one member of the packed driver by its captured instance name.
    // Called by case8114() for the two cells that drive I2.
    auto *output = find_member("$1877");
    auto *driver = find_member("$28689");
    auto *original_tile = driver->tile.peer;
    const auto driver_slot = driver->pos;
    const auto output_slot = output->pos;
    require(output->tile.peer == original_tile && driver_slot != output_slot,
            "expected the packed driver and its output at the same Tile");

    startMovingStageTimers(router);
    std::string reason;
    const bool completed = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(completed && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving failed to connect 28688/I3: " + reason);
    require(driver->tile.peer == original_tile && driver->pos == driver_slot &&
                output->tile.peer == original_tile && output->pos == output_slot,
            "Moving displaced the packed I2 driver despite a route from its original site");
    const auto inputs = router.movingInputTasks(*trigger.to, trigger.net);
    require(std::ranges::any_of(inputs, [&](const auto &input)
    {
        return input.to == trigger.to && input.to_port == "I2" && router.routeTaskIsComplete(input);
    }), "Moving left 28688/I2 disconnected");
}
// Reconnect a moved sink to its packed input driver without displacing either member.
// Called by runRoutingEngineRegression() for 8.114_moving_preserves_packed_input_driver.
} // namespace routing_engines
