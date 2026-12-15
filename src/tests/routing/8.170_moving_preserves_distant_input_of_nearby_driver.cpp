#include "MovingCheckpoint.h"
#include "MovingLimits.h"

#include <algorithm>
#include <filesystem>
#include <utility>

namespace routing_engines
{
void case8170()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(router.moving_trunks_stage && trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$31392") &&
            trigger.from_port == "O" && trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$37369") &&
            trigger.to_port == "I3" && !router.routeTaskIsComplete(trigger), "expected 31392/O to 37369/I3");
    const auto input = [&](rtl::Inst &cell, std::string_view port)
    {
        const auto inputs = router.movingInputTasks(cell);
        const auto found = std::ranges::find(inputs, port, &Task::to_port);
        require(found != inputs.end() && found->from, "missing input on " + std::string(port));
        return *found;
    };
    // Resolve an input through its current physical binding, including packed outputs.
    // Called by case8170() for the distant input, the moved sink and its load.
    // Each port has a different binding.

    const auto distant = input(*trigger.from, "I2");
    const auto load = input(*trigger.to, "I0").from;
    require(distant.from->makeName(FULL_NAME_LIMIT).ends_with("$13616") &&
                load->makeName(FULL_NAME_LIMIT).ends_with("$13617"), "unexpected input drivers");
    require(router.routeTaskIsComplete(input(*trigger.to, "I4")), "missing initial branch to 37369/I4");
    const auto driver_site = std::pair{trigger.from->tile.peer, trigger.from->pos};
    const auto distant_site = std::pair{distant.from->tile.peer, distant.from->pos};

    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(connected) && !router.routeStageSearchCancelled() && router.routeTaskIsComplete(trigger),
            "Moving did not connect 37369/I3. " + reason);
    require(driver_site == std::pair{trigger.from->tile.peer, trigger.from->pos} &&
                distant_site == std::pair{distant.from->tile.peer, distant.from->pos},
            "Moving displaced 31392 or its distant input driver 13616");
    for (const auto port : {"I0", "I1", "I3", "I4"})
        require(router.routeTaskIsComplete(input(*trigger.to, port)), "unfinished input of 37369 on " + std::string(port));
    const auto data = input(*load, "D");
    require(pnr::route_detail::movingSourcePlacementOwner(data.from) == trigger.to &&
                router.routeTaskIsComplete(data), "missing packed output to 13617/D");
}
// Connect a nearby trunk without moving either end of its driver's distant input.
// Called by runRoutingEngineRegression() for 8.170_moving_preserves_distant_input_of_nearby_driver.
// Each live input and the packed output have separate route bindings.
} // namespace routing_engines
