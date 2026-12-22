#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <algorithm>
#include <filesystem>

namespace routing_engines
{
void case8189()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    auto *driver = trigger.from;
    auto *sink = trigger.to;
    require(router.moving_trunks_stage && !trigger.fanout && driver && sink &&
            driver->makeName(FULL_NAME_LIMIT).ends_with("$12674") && trigger.from_port == "Q" &&
            sink->makeName(FULL_NAME_LIMIT).ends_with("$12307") && trigger.to_port == "D" &&
            driver->coord == Coord{55, 83} && driver->pos == 8 && sink->coord == Coord{33, 74} && sink->pos == 8 &&
            !router.routeTaskIsComplete(trigger), "expected pending Moving Trunks connection 12674/Q to 12307/D");
    const auto landing_owner = [&]
    {
        const auto owners = fpga::findNetOwnersByNode(*checkpoint.device.getTile(32, 74), fpga::CB_NODE_DST, 2305);
        require(owners.size() == 1, "expected one owner of (32,74)/DST_2305");
        auto *net = owners.front().net;
        const auto &binding = net->routes.at(owners.front().binding_index);
        return Task{binding.from, binding.to, net, binding.from_port, binding.to_port, binding.route_name};
    };
    // Resolve the current owner from the live leases before and after preemption.
    // Called by case8189().
    const auto displaced = landing_owner();
    require(displaced.to && displaced.to->makeName(FULL_NAME_LIMIT).ends_with("$30469") &&
            displaced.to_port == "I2" && router.routeTaskIsComplete(displaced),
            "expected the complete route to 30469/I2 on the occupied Landing");

    startMovingStageTimers(router);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(connected && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            "driver search failed before finding a workable output for 12674/Q. " + reason);
    require(driver->coord == Coord{55, 74} && driver->pos == 76 && sink->coord == Coord{33, 74} && sink->pos == 8,
            "expected the later driver slot (55,74)/76 with the original sink");
    const auto owner = landing_owner();
    require(owner.net == trigger.net && owner.from == driver && owner.to == sink && router.routeTaskIsComplete(displaced),
            "the displaced route or the new owner's Landing is incomplete");
    const auto inputs = router.movingInputTasks(*driver);
    for (const auto port : {"D", "CE", "R"})
    {
        const auto input = std::ranges::find(inputs, port, &Task::to_port);
        require(input != inputs.end() && router.routeTaskIsComplete(*input),
                "unfinished input 12674/" + std::string(port));
    }
}
// Keep enough occupied retrace work for a different driver slot after a refused replacement.
// Called by runRoutingEngineRegression() for 8.189_moving_reserves_retrace_states_for_other_driver_slots.
// The three input bindings need independent checks against live route storage.
} // namespace routing_engines
