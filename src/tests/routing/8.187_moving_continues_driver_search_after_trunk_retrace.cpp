#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <algorithm>
#include <filesystem>

namespace routing_engines
{
void case8187()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    auto *driver = trigger.from;
    auto *sink = trigger.to;
    require(router.moving_trunks_stage && !trigger.fanout && driver && sink &&
            driver->makeName(FULL_NAME_LIMIT).ends_with("$13908") && trigger.from_port == "Q" &&
            sink->makeName(FULL_NAME_LIMIT).ends_with("$30997") && trigger.to_port == "I0" &&
            driver->coord == Coord{52, 76} && driver->pos == 136 &&
            sink->coord == Coord{56, 69} && sink->pos == 11 && !router.routeTaskIsComplete(trigger),
            "expected pending Moving Trunks connection 13908/Q to 30997/I0");

    const auto jump_owner = [&]
    {
        const auto owners = fpga::findNetOwnersByNode(*checkpoint.device.getTile(66, 69), fpga::CB_NODE_SRC, 2305);
        require(owners.size() == 1, "expected one owner of (66,69)/SRC_2305");
        auto *net = owners.front().net;
        const auto &binding = net->routes.at(owners.front().binding_index);
        return Task{binding.from, binding.to, net, binding.from_port, binding.to_port, binding.route_name};
    };
    // Look up the current owner again after preemption can change the route storage.
    // Called by case8187() before and after Moving.
    auto displaced = jump_owner();
    require(displaced.from && displaced.from->makeName(FULL_NAME_LIMIT).ends_with("$11314") &&
            displaced.from_port == "Q" && displaced.to && displaced.to->makeName(FULL_NAME_LIMIT).ends_with("$31162") &&
            displaced.to_port == "I3" && router.routeTaskIsComplete(displaced),
            "expected 11314/Q to 31162/I3 on the occupied JUMP");

    startMovingStageTimers(router);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(connected && router.routeTaskIsComplete(trigger) && !router.routeStageSearchCancelled(),
            "Moving stopped before completing 13908/Q to 30997/I0. " + reason);
    require(driver->coord == Coord{65, 69} && driver->pos == 4 && sink->coord == Coord{56, 69} && sink->pos == 11,
            "expected the next working driver site (65,69)/4 with the sink unchanged");
    const auto owner = jump_owner();
    require(owner.net == trigger.net && owner.from == driver && owner.to == sink &&
            router.routeTaskIsComplete(displaced), "preemption lost the displaced route or failed to transfer SRC_2305");
    const auto inputs = router.movingInputTasks(*driver);
    for (const auto port : {"D", "CE", "R"})
    {
        const auto input = std::ranges::find(inputs, port, &Task::to_port);
        require(input != inputs.end() && router.routeTaskIsComplete(*input),
                "unfinished input 13908/" + std::string(port));
    }
}
// Continue driver placement when a retraced trunk succeeds but its driver inputs cannot reconnect.
// Called by runRoutingEngineRegression() for 8.187_moving_continues_driver_search_after_trunk_retrace.
// Each input has its own binding and route completion check.
} // namespace routing_engines
