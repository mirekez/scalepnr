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
void case8105()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    using pnr::route_detail::RouteTaskObserver;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$12630") && trigger.from_port == "Q" &&
                trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28708") && trigger.to_port == "I3",
            "expected the captured move of 12630/Q to 28708/I3");

    const auto sibling = std::ranges::find_if(checkpoint.insts, [](auto *cell)
    {
        return cell && cell->makeName(FULL_NAME_LIMIT).ends_with("$29339");
    });
    require(sibling != checkpoint.insts.end() && (*sibling)->tile.peer, "missing displaced Fanout sink 29339");
    const auto *original_tile = (*sibling)->tile.peer;
    const auto original_slot = (*sibling)->pos;
    std::array<std::optional<Task>, 6> sink_inputs;
    const auto original_inputs = router.movingInputTasks(**sibling);
    const auto fanout = std::ranges::find_if(original_inputs, [&](const Task &task)
    {
        return task.to_port == "I1" && task.from && task.from_port == "Q" &&
               task.from->makeName(FULL_NAME_LIMIT).ends_with("$12625") && router.routeTaskIsComplete(task);
    });
    require(fanout != original_inputs.end(), "missing completed 12625/Q to 29339/I1 before Moving");
    const auto *driver_tile = fanout->from->tile.peer;
    const auto driver_slot = fanout->from->pos;
    bool reconnected = false;
    const auto observe = [&](const Task &task, std::string_view, bool entering)
    {
        if (entering || !task.to || task.to_port.size() != 2 || task.to_port[0] != 'I' ||
            task.to_port[1] < '0' || task.to_port[1] > '5' || !router.routeTaskIsComplete(task))
            return;
        const auto pin = task.to_port[1] - '0';
        if (task.to == trigger.to)
            sink_inputs[pin] = task;
        else if (task.to == *sibling && task.to_port == "I1")
            reconnected = task.from == fanout->from && task.from_port == fanout->from_port;
    };
    // Record which inputs actually finished while moving this sink.
    // Called by TaskCongestionDiagnostic on entry to and return from each routing call.
    const RouteTaskObserver::Callback callback(observe);
    const auto old = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = old; });
    startMovingStageTimers(router);
    std::string reason;
    const bool completed = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(completed && !router.routeStageSearchCancelled(), "Moving failed to reconnect 28708: " + reason);
    require((*sibling)->tile.peer == original_tile && (*sibling)->pos == original_slot,
            "reconnecting 28708 caused an unnecessary move of 29339");
    require(router.routeTaskIsComplete(*fanout), "12625/Q lost its Fanout to 29339/I1");
    require(reconnected || (fanout->from->tile.peer == driver_tile && fanout->from->pos == driver_slot),
            "12625 moved without reconnecting 29339/I1");
    for (const int pin : {0, 1, 2, 3})
        require(sink_inputs[pin] && router.routeTaskIsComplete(*sink_inputs[pin]),
                "28708 lost a routed input after Moving");
}
// Verify the original Fanout stays connected or is reconnected if its driver moves.
// Called by runRoutingEngineRegression() for 8.105_moving_reconnects_displaced_fanout_at_fixed_endpoints.
// Each input needs a live binding check after the last nested move has returned.
} // namespace routing_engines
