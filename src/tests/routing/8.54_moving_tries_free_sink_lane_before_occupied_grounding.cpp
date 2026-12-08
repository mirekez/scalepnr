#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case854()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, blocked_relay{5, 4}, free_relay{5, 5}, sink_at{8, 4};
    constexpr int alternative_arrival = 74, alternative_lane = 11;
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    mesh.packable(sink_at);
    driver.outline.fixed = true;
    auto &sink_tile = mesh.tile(sink_at);
    sink_tile.tile_type->elements.push_back({.name = "alternate_lane", .type = ELEMENT_LUT5, .bitmap_pos = 2});
    sink_tile.tile_type->pin_map.nodes[{"LUT6", "I0", alternative_lane}].setBit(secondary_local);
    auto &sink = mesh.cell(sink_at, "sink", {{"I0", false}}, true);

    auto &signal = mesh.net(driver, "O", sink, "I0", "signal");
    auto request = mesh.task(signal, driver, sink);
    mesh.line({source, blocked_relay, sink_at});
    Route expected{mesh.pin(source, output_local, true),
                   mesh.jump(source, free_relay, output_local, landing_node, 0, true),
                   mesh.jump(free_relay, sink_at, landing_node, alternative_arrival)};
    mesh.ground(expected, sink_at, alternative_arrival, secondary_local);

    constexpr Coord other_source{1, 1}, other_sink{8, 1};
    const auto transit = connection(mesh, other_source, other_sink);
    Route owned{mesh.pin(other_source, output_local, true),
                mesh.jump(other_source, blocked_relay, output_local, 71, 7, true),
                mesh.jump(blocked_relay, sink_at, 71, landing_node, 9),
                mesh.jump(sink_at, other_sink, landing_node, 72, 7)};
    mesh.ground(owned, other_sink, 72);
    mesh.finalize();
    mesh.store(transit, owned);

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    std::string reason;
    const bool completed = router.moveUnfinishedTrunk(request, nullptr, &reason);
    require(completed, reason);
    require(sink.coord == sink_at && sink.pos == alternative_lane && driver.coord == source,
            "Moving did not keep both Tiles while choosing the free sink lane");
    require(std::ranges::none_of(router.failure_decisions, [](const auto &decision)
    {
        return decision.contains("TRUNK_LEASE_REJECT phase=replacement_proof");
    }), "Moving tried to replace an owner before checking the free sink lane");
    // Detect a replacement proof at the original occupied Grounding.
    // Called for each recorded Moving decision in case854().
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(transit), owned);
    require(router.route_stats.preempt_success == 0, "Moving displaced the original transit");
    mesh.audit();
}
// Prefer another free sink lane on the same Tile before proving occupied Grounding.
// Called by runRoutingEngineRegression() for 8.54_moving_tries_free_sink_lane_before_occupied_grounding.

} // namespace routing_engines
