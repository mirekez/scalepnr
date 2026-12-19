#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"

#include <array>
#include <filesystem>
#include <optional>
#include <utility>

namespace routing_engines
{
void case8101()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    using pnr::route_detail::RouteTaskObserver;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$14213") && trigger.from_port == "Q" &&
                trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28686") && trigger.to_port == "I2",
            "expected the captured move of 14213/Q to 28686/I2");

    // Start I0 without a retained prefix so Moving exercises driver placement.
    // The unmodified prefix case is covered separately by 8.102.
    bool removed = false;
    for (auto &net : checkpoint.module->nets)
    {
        const auto binding = std::ranges::find_if(net.routes, [&](const auto &route)
        {
            return route.to == trigger.to && route.to_port == "I0";
        });
        if (binding == net.routes.end())
            continue;
        removed = fpga::unrouteNetRoute(net, binding - net.routes.begin());
        break;
    }
    require(removed, "the captured I0 route must exist before the relocation case");

    // An unbound output can still use this free Takeoff to keep 28672 in place.
    // Reserve the departure so the test exercises the driver's input replacements.
    auto &busy = checkpoint.device.getTile(57, 88)->cb.src_busy.nodes;
    require(!busy.testBit(161), "expected an available SRC_161 after removing I0");
    busy.setBit(161);

    std::array<std::optional<Task>, 5> sink_inputs, driver_inputs;
    rtl::Inst *driver = nullptr;
    const auto observe = [&](const Task &task, std::string_view, bool entering)
    {
        if (task.to == trigger.to && task.to_port == "I0")
            driver = task.from;
        if (entering || !task.to || (task.to != trigger.to && task.to != driver) ||
            task.to_port.size() != 2 || task.to_port[0] != 'I' ||
            task.to_port[1] < '0' || task.to_port[1] > '4' || !router.routeTaskIsComplete(task))
            return;
        auto &inputs = task.to == trigger.to ? sink_inputs : driver_inputs;
        inputs[task.to_port[1] - '0'] = task;
    };
    // Remember completed input bindings through slot changes and recursive driver moves.
    // Called by TaskCongestionDiagnostic at each routing call boundary.
    const RouteTaskObserver::Callback callback(observe);
    const auto old = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = old; });
    startMovingStageTimers(router);
    std::string reason;
    const bool completed = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason, false, nullptr,
        nullptr, nullptr, std::pair{trigger.to->coord, trigger.to->pos}, /*allow_child_moves=*/true);
    require(completed && !router.routeStageSearchCancelled(), "Moving failed to reconnect 28686: " + reason);
    require(driver && driver->makeName(FULL_NAME_LIMIT).ends_with("$28672"),
            "the captured move must reconnect 28672/O to 28686/I0");
    for (const auto &input : sink_inputs)
        require(input && router.routeTaskIsComplete(*input), "28686 lost an input during the move");
    require(driver->coord != Coord{56, 88} || driver->pos != 135,
            "the fixed driver bypassed the input replacement case");
    for (const auto &input : driver_inputs)
        require(input && input->to == driver && router.routeTaskIsComplete(*input),
                "28672 lost an input during the move");
}
// Verify simultaneous input Landing and completion of both cells within one Moving deadline.
// Called by runRoutingEngineRegression() for 8.101_moving_limits_input_landing_replacements.
// Each input has a distinct live route binding that must survive later moves in the recursion.
} // namespace routing_engines
