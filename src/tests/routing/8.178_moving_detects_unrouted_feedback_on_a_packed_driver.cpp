#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <algorithm>
#include <filesystem>
#include <utility>

namespace routing_engines
{
void case8178()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(router.moving_trunks_stage && trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$2366") &&
            trigger.from_port == "O" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$13606") &&
            trigger.to_port == "D" && !router.routeTaskIsComplete(trigger), "expected 2366/O to 13606/D");
    const auto input = [&](rtl::Inst &cell, std::string_view port)
    {
        const auto inputs = router.movingInputTasks(cell);
        const auto found = std::ranges::find(inputs, port, &Task::to_port);
        require(found != inputs.end() && found->from, "missing input on " + std::string(port));
        return *found;
    };
    // Resolve an input through its current physical binding, including packed outputs.
    // Called by case8178() for the packed driver, receiver and existing load.
    // Each port has a different binding.

    auto *driver = pnr::route_detail::movingSourcePlacementOwner(trigger.from);
    require(driver && driver->makeName(FULL_NAME_LIMIT).ends_with("$31367"), "expected packed driver 31367");
    const auto feedback = input(*driver, "I4");
    require(feedback.from == trigger.to && !router.routeTaskIsComplete(feedback), "expected unrouted feedback");
    const auto load = std::ranges::find_if(checkpoint.insts, [&](auto *cell)
    {
        return cell && cell->makeName(FULL_NAME_LIMIT).ends_with("$31370");
    });
    require(load != checkpoint.insts.end(), "missing load 31370");
    const auto branch = input(**load, "I1");
    require(branch.from == trigger.to && router.routeTaskIsComplete(branch), "missing branch to 31370/I1");
    const auto prior = input(*driver, "I0");
    require(router.routeTaskIsComplete(prior), "missing original input on 31367/I0");
    const auto site = std::pair{driver->tile.peer, driver->pos};

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving did not connect 2366/O to 13606/D. " + reason);
    require(site == std::pair{driver->tile.peer, driver->pos}, "displaced the packed driver");
    require(router.routeTaskIsComplete(prior), "lost 31367/I0");
    require(router.routeTaskIsComplete(branch), "lost 31370/I1");
    for (const auto port : {"CE", "R"})
        require(router.routeTaskIsComplete(input(*trigger.to, port)), "lost control " + std::string(port));
}
// Preserve a packed driver when its feedback receiver has fewer other inputs.
// Called by runRoutingEngineRegression() for 8.178_moving_detects_unrouted_feedback_on_a_packed_driver.
// The control pins have separate bindings that must both survive the move.
} // namespace routing_engines
