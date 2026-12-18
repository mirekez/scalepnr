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
struct EndRetraceObservation {};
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
            "expected an occupied Landing at (57,85)");
    // The old site can use DST_244 and a remote placement can use DST_2305.
    // The snapshot already occupies the second departure. Reserve the first as well.
    auto &first_exit = checkpoint.device.getTile(57, 86)->cb.src_busy.nodes;
    auto &second_exit = checkpoint.device.getTile(66, 85)->cb.src_busy.nodes;
    require(!first_exit.testBit(241) && second_exit.testBit(2305),
            "expected a free departure to DST_244 and an occupied departure to DST_2305");
    first_exit.setBit(241);

    // The remote Takeoff can now replace all four branches and bypass the occupied Landing.
    // Protect that tree so this case continues to exercise the short retrace through DST_21.
    const std::vector<fpga::RouteCutNode> remote_jump{
        {{57, 75}, fpga::CB_NODE_SRC, 1792}, {{66, 75}, fpga::CB_NODE_DST, 1792}};
    const auto remote = fpga::findNetRouteCutVictims(remote_jump);
    require(remote.size() == 4, "expected four branches on the remote Takeoff");
    for (const auto &owner : remote)
        owner.net->route_protected = true;

    const auto trunk_work_at_entry = work(Engine::moving_trunk);
    std::uint64_t trunk_work = 0;
    bool observed = false;
    bool completed_without_retrace = false;
    const auto original = std::pair{driver.coord, driver.pos};
    bool valid_retrace = false;
    bool occupied = false;
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        // Exit callbacks run in a destructor. Stop on entry to the next task instead.
        if (entering && (observed || completed_without_retrace))
            throw EndRetraceObservation{};
        if (task.from_port != "O" || task.to_port != "I1" ||
            !task.net_name.ends_with("$29372.A[1]") ||
            !task.to->makeName(FULL_NAME_LIMIT).ends_with("$29372"))
            return;
        if (operation == "routeNetTask" && !entering && !observed)
            completed_without_retrace = router.routeTaskIsComplete(task);
        if (operation != "driverMoving" || observed)
            return;
        if (entering)
        {
            occupied = crossbar.cb.dst_busy.nodes.testBit(21) || crossbar.cb.joint_busy.nodes.testBit(35);
            return;
        }
        if (!router.routeTaskIsComplete(task))
            return;
        const auto *route = pnr::findBoundRoute(task.net, task.from, task.to, task.from_port,
                                              task.to_port, task.net_name);
        trunk_work = work(Engine::moving_trunk) - trunk_work_at_entry;
        const auto path = route ? traceToDriver(*route) : std::vector<Wire>{};
        std::cout << std::format("I1 from ({},{})/{} with {} stored and {} complete fragments, work={}\n",
                                 driver.coord.x, driver.coord.y, driver.pos, route ? route->size() : 0,
                                 path.size(), trunk_work);
        const bool placed = std::pair{driver.coord, driver.pos} == original;
        const bool relocated = driver.coord == Coord{59, 84} && driver.pos == 3;
        valid_retrace = route && ((placed && path.size() <= 20) || (relocated && path.size() == 5)) &&
            fpga::routeUsesNode(path, crossbar, fpga::CB_NODE_DST, 21,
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
    catch (const EndRetraceObservation &)
    {
    }

    require(!completed_without_retrace, "29372/I1 finished without exercising the fixed driver retrace");
    require(observed, "Moving did not finish the fixed driver retrace for 29372/I1");
    require(occupied, "Landing through (57,85)/DST_21 and JOINT_35 had no incumbent");
    for (const auto &owner : remote)
    {
        auto &binding = owner.net->routes.at(owner.binding_index);
        const auto *route = fpga::routeBindingStorage(binding);
        const auto path = route ? traceToDriver(*route) : std::vector<Wire>{};
        require(route && fpga::isRouteComplete(path) &&
                    fpga::routeUsesNode(path, *checkpoint.device.getTile(57, 75), fpga::CB_NODE_SRC, 1792,
                                        /*transit_only=*/false, /*owned_only=*/false),
                "the short retrace displaced a protected remote branch");
    }
    require(valid_retrace, "Moving did not commit the short retrace through (57,85)/DST_21");
    require(trunk_work > 0 && trunk_work <= 30000,
            "the short fixed retrace used " + std::to_string(trunk_work) + " trunk search states");
    std::cout << "29375/O reached 29372/I1 through the short occupied Landing. "
              << "Moving used " << trunk_work << " trunk search states.\n";
}
// Force a shared output and check the short occupied Landing under the normal Moving limits.
// Called by runRoutingEngineRegression() for 8.91_moving_retraces_short_occupied_landing.
} // namespace routing_engines
