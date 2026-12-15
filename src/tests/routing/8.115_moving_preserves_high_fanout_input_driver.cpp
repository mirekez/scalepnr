#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <algorithm>
#include <filesystem>
#include <vector>

namespace routing_engines
{
void case8115()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    using Task = pnr::RouteDesign::RouteTask;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$12354") &&
                trigger.from_port == "Q" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$30524") &&
                trigger.to_port == "I2" && !router.routeTaskIsComplete(trigger),
            "expected the unfinished Fanout from 12354/Q to 30524/I2");
    const auto driver = std::ranges::find_if(checkpoint.insts, [](auto *cell)
    {
        return cell && cell->makeName(FULL_NAME_LIMIT).ends_with("$28083");
    });
    require(driver != checkpoint.insts.end() && (*driver)->tile.peer, "missing the I4 driver");
    auto *original_tile = (*driver)->tile.peer;
    const auto original_slot = (*driver)->pos;
    std::vector<Task> siblings;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
        {
            if (binding.from != *driver || binding.from_port != "O" || !binding.to || binding.to == trigger.to)
                continue;
            Task sibling{.from = binding.from, .to = binding.to, .net = &net,
                         .from_port = binding.from_port, .to_port = binding.to_port,
                         .net_name = binding.route_name};
            if (router.routeTaskIsComplete(sibling))
                siblings.push_back(std::move(sibling));
        }
    require(siblings.size() >= 16, "missing completed Fanouts of 28083/O");
    startMovingStageTimers(router);
    std::string reason;
    const bool completed = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(completed && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving failed to connect 30524/I2: " + reason);
    require((*driver)->tile.peer == original_tile && (*driver)->pos == original_slot,
            "Moving displaced 28083 despite a route from its original placement");
    const auto inputs = router.movingInputTasks(*trigger.to, trigger.net);
    require(std::ranges::any_of(inputs, [&](const Task &input)
    {
        return input.from == *driver && input.to == trigger.to && input.to_port == "I4" &&
               router.routeTaskIsComplete(input);
    }), "Moving left 28083/O to 30524/I4 disconnected");
    for (auto &sibling : siblings)
        require(router.routeTaskIsComplete(sibling), "Moving disconnected a sibling on " + sibling.net_name);
}
// Reconnect a moved sink while retaining its high-fanout input driver and completed siblings.
// Called by runRoutingEngineRegression() for 8.115_moving_preserves_high_fanout_input_driver.
} // namespace routing_engines
