#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"

#include <algorithm>
#include <array>
#include <filesystem>
#include <optional>
#include <utility>

namespace routing_engines
{
void case8104()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    using pnr::route_detail::RouteTaskObserver;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$28617") && trigger.from_port == "O" &&
                trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28616") && trigger.to_port == "I1",
            "expected the captured move of 28617/O to 28616/I1");

    const auto driver = std::ranges::find_if(checkpoint.insts, [](auto *cell)
    {
        return cell && cell->makeName(FULL_NAME_LIMIT).ends_with("$28037");
    });
    require(driver != checkpoint.insts.end() && (*driver)->tile.peer, "missing high-fanout driver 28037");
    const auto *original_tile = (*driver)->tile.peer;
    const auto original_slot = (*driver)->pos;
    std::array<std::optional<Task>, 6> sink_inputs;
    const auto observe = [&](const Task &task, std::string_view, bool entering)
    {
        if (entering || !task.to || task.to_port.size() != 2 || task.to_port[0] != 'I' ||
            task.to_port[1] < '0' || task.to_port[1] > '5' || !router.routeTaskIsComplete(task))
            return;
        const auto pin = task.to_port[1] - '0';
        if (task.to == trigger.to)
            sink_inputs[pin] = task;
    };
    // Record which inputs actually finished while moving this sink.
    // Called by TaskCongestionDiagnostic on entry to and return from each routing call.
    const RouteTaskObserver::Callback callback(observe);
    const auto old = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = old; });
    startMovingStageTimers(router);
    std::string reason;
    const bool completed = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(completed && !router.routeStageSearchCancelled(), "Moving failed to reconnect 28616: " + reason);
    require((*driver)->tile.peer == original_tile && (*driver)->pos == original_slot,
            "reconnecting 28616 caused an unnecessary move of 28037");
    for (const int pin : {0, 1, 3, 4})
        require(sink_inputs[pin] && router.routeTaskIsComplete(*sink_inputs[pin]),
                "28616 lost a routed input after Moving");
}
// Reconnect a sink whose input drivers have many other outputs to route in the same move.
// Called by runRoutingEngineRegression() for 8.104_moving_prioritizes_nearby_fanout_inputs.
// Each input needs a live binding check after the last nested move has returned.
} // namespace routing_engines
