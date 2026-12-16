#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <cstdlib>
#include <filesystem>
#include <utility>
#include <vector>

namespace routing_engines
{
void case8180()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(router.moving_trunks_stage && trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$9329") &&
            trigger.from_port == "Q" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$28270") &&
            trigger.to_port == "I2" && !router.routeTaskIsComplete(trigger), "expected 9329/Q to 28270/I2");
    const auto origin = trigger.to->coord;
    const auto distance = [&](Coord at)
    {
        return std::abs(at.x - origin.x) + std::abs(at.y - origin.y);
    };
    // Measure the distance to the original sink even if it moves several times.
    // Called by case8180() before the move and after the forward retry.
    const int separation = distance(trigger.from->coord);
    std::vector<Task> branches;
    for (auto &net : checkpoint.module->nets)
        for (const auto &binding : net.routes)
            if (binding.from && binding.to && binding.from_port == "O" &&
                binding.from->makeName(FULL_NAME_LIMIT).ends_with("$401"))
                branches.push_back({binding.from, binding.to, &net, binding.from_port, binding.to_port, binding.route_name});
    require(branches.size() == 13, "expected thirteen branches of 401/O");
    for (const auto &branch : branches)
        require(router.routeTaskIsComplete(branch), "incomplete original branch of 401/O");

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving did not finish 9329/Q to 28270/I2. " + reason);
    require(2 * distance(trigger.to->coord) <= separation, "restart lost the original output proximity preference");
    const auto inputs = router.movingInputTasks(*trigger.to);
    require(inputs.size() == 4, "expected four active inputs of 28270");
    for (const auto &input : inputs)
        require(router.routeTaskIsComplete(input), "lost input " + input.to_port);
    for (auto &branch : branches)
    {
        router.canonicalizeRouteTaskSource(branch);
        require(router.routeTaskIsComplete(branch), "lost an output branch of 401/O");
    }
}
// Verify that the second forward trace still favors sites near the original output loads.
// Called by runRoutingEngineRegression() for 8.180_moving_restarts_near_the_original_output_loads.
// Each packed output branch and input has an independent route binding.
} // namespace routing_engines
