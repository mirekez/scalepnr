#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <algorithm>
#include <filesystem>
#include <utility>

namespace routing_engines
{
void case8179()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$13638") &&
            trigger.from_port == "Q" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28655") &&
            trigger.to_port == "I0" && !router.routeTaskIsComplete(trigger), "expected 13638/Q to 28655/I0");
    const auto input = [&](rtl::Inst &cell, std::string_view port)
    {
        const auto inputs = router.movingInputTasks(cell);
        const auto found = std::ranges::find(inputs, port, &Task::to_port);
        require(found != inputs.end() && found->from, "missing input on " + std::string(port));
        return *found;
    };
    // Resolve an input through its current physical binding, including packed outputs.
    // Called by case8179() for the sink and the downstream registers.
    // Each port has a different binding.

    auto *driver = input(*trigger.to, "I2").from;
    require(driver->makeName(FULL_NAME_LIMIT).ends_with("$28656"), "expected 28656 on I2");
    const auto site = std::pair{driver->tile.peer, driver->pos};
    const auto upstream = router.movingInputTasks(*driver);
    require(upstream.size() == 5, "expected five inputs of 28656");
    const auto preserve_inputs = [&]
    {
        for (const auto port : {"I1", "I2", "I3"})
            require(router.routeTaskIsComplete(input(*trigger.to, port)), "missing 28655/" + std::string(port));
        for (const auto &branch : upstream)
            require(router.routeTaskIsComplete(branch), "missing 28656/" + branch.to_port);
    };
    // Check the three existing inputs and the five upstream connections.
    // Called by case8179() before and after Moving.
    // Each input has its own binding and route completion state.
    preserve_inputs();
    const auto receiver = std::ranges::find_if(checkpoint.insts, [&](auto *cell)
    {
        return cell && cell->makeName(FULL_NAME_LIMIT).ends_with("$12688");
    });
    require(receiver != checkpoint.insts.end(), "missing downstream register 12688");
    const auto output = input(**receiver, "D");
    require(output.from == trigger.to && router.routeTaskIsComplete(output), "expected 28655/O to 12688/D");

    startMovingStageTimers(router);
    std::string reason;
    const bool connected = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(connected && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            "Moving did not connect 13638/Q to 28655/I0. " + reason);
    require(site == std::pair{driver->tile.peer, driver->pos}, "displaced the driver of 28655/I2");
    preserve_inputs();
    require(router.routeTaskIsComplete(input(**receiver, "D")), "lost 12688/D");
    require(router.routeTaskIsComplete(input(**receiver, "CE")), "lost 12688/CE");
}
// Connect a distant source while preserving the input driver and the downstream register.
// Called by runRoutingEngineRegression() for 8.179_moving_preserves_driver_with_multiple_routed_inputs.
// Finding the receiver requires checking the original instance names in the capture.
} // namespace routing_engines
