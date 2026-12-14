#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"

#include <filesystem>
#include <utility>

namespace routing_engines
{
namespace
{
struct ObservedShortTrunk {};
}

void case893()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28682") && trigger.to_port == "I0" &&
                trigger.to->coord == Coord{23, 70},
            "the checkpoint must start before Moving reconnects 28682/I0");
    const auto &takeoff = *checkpoint.device.getTile(32, 92);
    const auto &grounding = *checkpoint.device.getTile(57, 91);
    bool occupied = false;
    bool observed = false;
    bool short_route = false;
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (observed && entering)
            throw ObservedShortTrunk{};
        if (operation != "driverMoving" || task.to != trigger.to || task.to_port != "I3" ||
            task.from_port != "O")
            return;
        if (entering)
        {
            occupied = takeoff.cb.src_busy.nodes.testBit(240) &&
                       grounding.cb.joint_busy.nodes.testBit(39) &&
                       grounding.cb.joint_busy.nodes.testBit(54);
            return;
        }
        if (!router.routeTaskIsComplete(task))
            return;
        const auto *route = pnr::findBoundRoute(task.net, task.from, task.to, task.from_port,
                                               task.to_port, task.net_name);
        short_route = route && route->size() <= 9 &&
            fpga::routeUsesNode(*route, takeoff, fpga::CB_NODE_SRC, 240, false, false) &&
            fpga::routeUsesNode(*route, grounding, fpga::CB_NODE_DST, 258, false, false);
        observed = true;
    };
    // Observe the committed driver retrace and stop before its enclosing move starts another connection.
    // Called by TaskCongestionDiagnostic when a routing call enters or exits.
    using pnr::route_detail::RouteTaskObserver;
    const RouteTaskObserver::Callback callback(observe);
    const auto old = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = old; });
    startMovingStageTimers(router);
    try
    {
        router.moveUnfinishedCell(trigger, nullptr, &trigger);
    }
    catch (const ObservedShortTrunk &)
    {
    }

    require(occupied, "the original Takeoff and both Grounding JOINTs must be occupied");
    require(observed && short_route, "Moving missed the short path connecting 28682/I3 through DST_258");
}
// Verify that a fixed driver can recover the short placement path with two occupied ends.
// Called by runRoutingEngineRegression() for 8.93_moving_retraces_two_occupied_endpoints.
} // namespace routing_engines
