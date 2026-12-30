#include "MovingTrunkReplay.h"

namespace routing_engines
{
void case8209()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(router.moving_trunks_stage && router.moving_input_cells.empty() &&
            trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$15972") &&
            trigger.from_port == "Q" && trigger.from->coord == Coord{10, 126} && trigger.from->pos == 12 &&
            trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$30793") &&
            trigger.to_port == "I1" && trigger.to->coord == Coord{61, 88} && trigger.to->pos == 15 &&
            !router.routeTaskIsComplete(trigger), "expected pending 15972/Q to 30793/I1 before Moving");

    const auto states = replayMovingTrunk(checkpoint, "15972/Q -> 30793/I1", 21784);
    require(states < 10'000'000, std::format("Deep Trunk expanded {} states", states));
}
// Reconnect the deep Trunk with every earlier connection intact.
// Called by runRoutingEngineRegression() for 8.209_moving_reconnects_deep_trunk.
} // namespace routing_engines
