#include "MovingCheckpoint.h"
#include "MovingLimits.h"
#include "RoutePreemption.h"

#include <filesystem>
#include <sstream>

namespace routing_engines
{
// Check that the trunk and driver inputs finish and rejected placements leave no Crossbar leases.
// Called by runRoutingEngineRegression() for 8.204_moving_shares_retrace_work_after_occupied_takeoff.
// Inputs can change drivers, so each Tile's leases must be matched to the individual bindings left after Moving.
void case8204()
{
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    auto *driver = trigger.from;
    auto *sink = trigger.to;
    require(router.moving_trunks_stage && driver && sink && trigger.from_port == "Q" && trigger.to_port == "I4" &&
            driver->coord == Coord{56, 87} && driver->pos == 4 && sink->coord == Coord{59, 89} && sink->pos == 11 &&
            !router.routeTaskIsComplete(trigger), "expected pending Moving Trunks connection 13600/Q to 31348/I4");

    startMovingStageTimers(router);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(connected && router.routeTaskIsComplete(trigger), "13600/Q to 31348/I4 failed: " + reason);
    for (const auto &input : router.movingInputTasks(*driver))
        require(router.routeTaskIsComplete(input), std::format("unfinished driver input 13600/{}", input.to_port));

    std::vector<rtl::Net *> nets;
    for (auto &net : checkpoint.module->nets)
        nets.push_back(&net);
    const fpga::CongestionAuditIndex owners(nets);
    for (auto &tile : checkpoint.device.tile_grid)
    {
        if (!tile.cb_type)
            continue;
        std::ostringstream detail;
        const auto audit = fpga::auditTileCongestion(tile, detail, owners);
        require(!audit.orphan_leases && !audit.missing_leases && !audit.conflicting_driver_nodes &&
                !audit.missing_registrations && !audit.stale_registrations, detail.str());
    }
}
} // namespace routing_engines
