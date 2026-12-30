#include "MovingTrunkReplay.h"

namespace routing_engines
{
// Bound the work of the complete feedback replay from 12204 to 37577.
// Called by runRoutingEngineRegression() for 8.208_moving_replays_deep_feedback.
void case8208()
{
    using pnr::route_detail::FULL_NAME_LIMIT;
    moving_checkpoint::MovingCheckpoint checkpoint;
    checkpoint.load(std::filesystem::path(__FILE__).replace_extension("jsonl.gz"));
    auto &router = checkpoint.tech.route;
    auto &trigger = checkpoint.trigger;
    require(router.moving_trunks_stage && router.moving_input_cells.empty() &&
            trigger.from && trigger.from->makeName(FULL_NAME_LIMIT).ends_with("$12204") &&
            trigger.from_port == "Q" && trigger.from->coord == Coord{24, 79} && trigger.from->pos == 132 &&
            trigger.to && trigger.to->makeName(FULL_NAME_LIMIT).ends_with("$37577") &&
            trigger.to_port == "I4" && trigger.to->coord == Coord{56, 86} && trigger.to->pos == 11 &&
            !router.routeTaskIsComplete(trigger), "expected pending 12204/Q to 37577/I4 before Moving");

    const auto states = replayMovingTrunk(checkpoint, "12204/Q -> 37577/I4", 21677);
    require(states < 2'000'000, std::format("Moving expanded {} states while closing feedback", states));
}
} // namespace routing_engines
