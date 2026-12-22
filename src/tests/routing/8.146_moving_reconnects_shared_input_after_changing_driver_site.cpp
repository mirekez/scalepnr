#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <filesystem>
#include <vector>

namespace routing_engines
{
void case8146()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(router.moving_trunks_stage && trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$15986") &&
            trigger.from->coord == Coord{10, 100} && trigger.from_port == "Q" && trigger.to &&
            trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$30712") && trigger.to_port == "I3" &&
            trigger.to->coord == Coord{55, 93} && !router.routeTaskIsComplete(trigger),
            "expected the unfinished Moving Trunk from 15986/Q to 30712/I3");

    std::vector<Task> branches;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
            if (binding.from && binding.from_port == "Q" && binding.to &&
                binding.from->makeName(FULL_NAME_LIMIT).ends_with("$10065") && binding.to != trigger.from)
            {
                branches.push_back({binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name});
                require(router.routeTaskIsComplete(branches.back()), "missing an original branch of 10065/Q");
            }
    require(branches.size() == 2 && branches.front().from->coord == Coord{55, 88},
            "expected two completed branches on the shared input driver");

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    // Hold 30712 as the parent move would, so relocating the sink cannot bypass 15986/D.
    const auto sink_site = std::pair{trigger.to->tile.peer, trigger.to->pos};
    pnr::RouteDesign::MovingConnectionFailure parent_failure;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason, nullptr, nullptr,
                                                        nullptr, &parent_failure);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving could not finish 15986/Q to 30712/I3. " + reason);
    require(sink_site == std::pair{trigger.to->tile.peer, trigger.to->pos} && trigger.from->coord != Coord{10, 100},
            "the fixed sink did not exercise driver relocation");
    const auto inputs = router.movingInputTasks(*trigger.from, trigger.net);
    const auto data = std::ranges::find_if(inputs, [](const Task &input)
    {
        return input.from && input.from->makeName(FULL_NAME_LIMIT).ends_with("$10065") &&
               input.from_port == "Q" && input.to_port == "D";
    });
    // Find the data input whose shared driver stayed fixed through four failed placements.
    // Called by case8146() after Moving has completed all recursive work.
    require(data != inputs.end() && router.routeTaskIsComplete(*data), "10065/Q did not reach 15986/D");
    for (auto &branch : branches)
    {
        router.canonicalizeRouteTaskSource(branch);
        require(router.routeTaskIsComplete(branch), "lost a sibling branch while moving 10065");
    }
}
// Hold the sink and reconnect the relocated driver, its shared input and both sibling branches.
// Called by runRoutingEngineRegression() for 8.146_moving_reconnects_shared_input_after_changing_driver_site.
// Each sibling has separate route storage and either endpoint may move during recursion.
} // namespace routing_engines
