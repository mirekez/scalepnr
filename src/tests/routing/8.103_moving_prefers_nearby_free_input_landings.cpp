#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"

#include <array>
#include <filesystem>
#include <optional>
#include <utility>

namespace routing_engines
{
void case8103()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    using pnr::route_detail::RouteTaskObserver;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$29394") && trigger.from_port == "O" &&
                trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$29388") && trigger.to_port == "I2",
            "expected the captured move of 29394/O to 29388/I2");

    std::array<std::optional<Task>, 6> sink_inputs, driver_inputs;
    const auto read_bindings = [&]
    {
        for (auto &net : checkpoint.module->nets)
            for (const auto &binding : net.routes)
            {
                if (!binding.to || binding.to_port.size() != 2 || binding.to_port[0] != 'I' ||
                    binding.to_port[1] < '0' || binding.to_port[1] > '5')
                    continue;
                const bool is_sink = binding.to == trigger.to;
                if (!is_sink && !binding.to->makeName(FULL_NAME_LIMIT).ends_with("$29390"))
                    continue;
                Task input{.from = binding.from, .to = binding.to, .net = &net,
                           .from_port = binding.from_port, .to_port = binding.to_port,
                           .net_name = binding.route_name};
                if (router.routeTaskIsComplete(input))
                    (is_sink ? sink_inputs : driver_inputs)[binding.to_port[1] - '0'] = input;
            }
    };
    // Include completed bindings that retained their route without entering a child task.
    // Called by case8103() before Moving and after it finishes the entire connection.
    // The checkpoint stores the eleven input bindings in separate variable-length net records.
    read_bindings();
    for (const auto &input : driver_inputs)
        require(input && router.routeTaskIsComplete(*input), "expected six routed inputs on 29390 before Moving");
    const auto observe = [&](const Task &task, std::string_view, bool entering)
    {
        if (entering || !task.to || task.to_port.size() != 2 || task.to_port[0] != 'I' ||
            task.to_port[1] < '0' || task.to_port[1] > '5' || !router.routeTaskIsComplete(task))
            return;
        const auto pin = task.to_port[1] - '0';
        if (task.to == trigger.to)
            sink_inputs[pin] = task;
        else if (task.to->makeName(FULL_NAME_LIMIT).ends_with("$29390"))
            driver_inputs[pin] = task;
    };
    // Record completed connections to the moved sink and its six-input driver.
    // Called by TaskCongestionDiagnostic on entry to and return from routing calls.
    const RouteTaskObserver::Callback callback(observe);
    const auto old = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = old; });
    startMovingStageTimers(router);
    std::string reason;
    const bool completed = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(completed && !router.routeStageSearchCancelled(), "Moving failed to reconnect 29388: " + reason);
    read_bindings();
    for (const int pin : {0, 1, 2, 4, 5})
        require(sink_inputs[pin] && router.routeTaskIsComplete(*sink_inputs[pin]),
                "29388 lost routed input I" + std::to_string(pin));
    auto *driver = sink_inputs[1]->from;
    require(driver && driver->makeName(FULL_NAME_LIMIT).ends_with("$29390"), "wrong driver of 29388/I1");
    for (const auto &input : driver_inputs)
        require(input && input->to == driver && router.routeTaskIsComplete(*input), "29390 lost a routed input");
}
// Replay a sink move where choosing a nearby driver with free input paths avoids cascading moves.
// Called by runRoutingEngineRegression() for 8.103_moving_prefers_nearby_free_input_landings.
// Each observed binding must still be complete after the other inputs have been routed.
} // namespace routing_engines
