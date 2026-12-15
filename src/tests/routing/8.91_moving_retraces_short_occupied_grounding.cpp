#include "MovingCheckpoint.h"
#include "SharedOutputSite.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"

#include <filesystem>
#include <iostream>
#include <utility>

namespace routing_engines
{
namespace
{
struct ObservedFixedRetrace {};
}

void case891()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("driver.jsonl.gz"));
    const SharedOutputSite shared_output(*checkpoint.device.getTile(52, 86));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$29372") && trigger.to_port == "I1" &&
            trigger.from && trigger.from_port == "O" && !router.routeTaskIsComplete(trigger),
            "expected the unsatisfied input 29372/I1 before Moving its driver");
    const auto physical_driver = std::ranges::find_if(checkpoint.insts, [](auto *inst)
    {
        return inst && inst->makeName(FULL_NAME_LIMIT).ends_with("$29375");
    });
    require(physical_driver != checkpoint.insts.end(), "the checkpoint must include cell 29375");
    const auto &driver = **physical_driver;
    const auto &crossbar = *checkpoint.device.getTile(57, 85);

    require(pnr::route_detail::movingSourcePlacementOwner(trigger.from) == &driver,
            "expected 29375/O to drive 29372/I1");
    require(crossbar.cb.dst_busy.nodes.testBit(21) || crossbar.cb.joint_busy.nodes.testBit(35),
            "expected an occupied Grounding at (57,85)");
    std::uint64_t trunk_work_at_entry = 0;
    std::uint64_t trunk_work = 0;
    bool observed = false;
    bool short_route = false;
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (observed && entering)
            throw ObservedFixedRetrace{};
        if (operation != "driverMoving" || task.from_port != "O" || task.to_port != "I1" ||
            !task.net_name.ends_with("$29372.A[1]") ||
            !task.to->makeName(FULL_NAME_LIMIT).ends_with("$29372"))
            return;
        if (entering)
        {
            trunk_work_at_entry = work(Engine::moving_trunk);
            return;
        }
        if (!router.routeTaskIsComplete(task))
            return;
        const auto *route = pnr::findBoundRoute(task.net, task.from, task.to, task.from_port,
                                              task.to_port, task.net_name);
        trunk_work = work(Engine::moving_trunk) - trunk_work_at_entry;
        short_route = route && route->size() == 5 && driver.coord == Coord{59, 84} &&
            driver.pos == 3 && fpga::routeUsesNode(*route, crossbar, fpga::CB_NODE_DST, 21,
                                                 /*transit_only=*/false, /*owned_only=*/false);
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
        pnr::RouteDesign::MovingConnectionFailure parent;
        router.routeWithDriverMoving(trigger, nullptr, nullptr, nullptr, nullptr, nullptr, &parent);
    }
    catch (const ObservedFixedRetrace &)
    {
    }

    require(observed && short_route, "Moving did not commit the short retrace through (57,85)/DST_21");
    require(trunk_work <= 30000,
            "the short fixed retrace used " + std::to_string(trunk_work) + " trunk search states");
    std::cout << "29375/O reached 29372/I1 through the short occupied Grounding. "
              << "Moving used " << trunk_work << " trunk search states.\n";
}
// Force a shared output and check the short occupied Grounding under the normal Moving limits.
// Called by runRoutingEngineRegression() for 8.91_moving_retraces_short_occupied_grounding.
} // namespace routing_engines
