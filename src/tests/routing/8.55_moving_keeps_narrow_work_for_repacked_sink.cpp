#include "Mesh.h"

namespace routing_engines
{

void case855()
{
    using namespace fpga;
    Mesh mesh(16, 10);
    constexpr Coord source{1, 4}, driver_candidate{3, 4}, first_relay{5, 4}, sink_site{12, 4};
    constexpr int alternate_slot = 11;
    auto &driver = mesh.cell(source, "driver", {{"O", true}}, true);
    mesh.packable(sink_site);
    auto &sink_tile = mesh.tile(sink_site);
    sink_tile.tile_type->elements.push_back({.name = "alternate_lut", .type = ELEMENT_LUT5, .bitmap_pos = 2});
    sink_tile.tile_type->pin_map.nodes[{"LUT6", "I0", alternate_slot}].setBit(secondary_local);
    auto &sink = mesh.cell(sink_site, "sink", {{"I0", false}}, true);
    sink.outline.fixed = sink.pnr_completed = true;
    mesh.packable(driver_candidate);
    auto &signal = mesh.net(driver, "O", sink, "I0", "repacked_sink");
    auto task = mesh.task(signal, driver, sink);
    mesh.line({driver_candidate, first_relay, sink_site});

    auto incumbent = connection(mesh, {1, 1}, {12, 1});
    Route occupied{mesh.pin(incumbent.from->coord, output_local, true),
                   mesh.jump(incumbent.from->coord, first_relay, output_local, 71, 7, true),
                   mesh.jump(first_relay, sink_site, 71, landing_node, 9),
                   mesh.jump(sink_site, incumbent.to->coord, landing_node, 72, 7)};
    mesh.ground(occupied, incumbent.to->coord, 72);

    constexpr int decoy_arrival = 80, decoy_lanes = 6, decoy_grounding = 51, free_grounding = 72;
    for (int x = 3; x < 11; ++x)
        for (int input = 0; input < decoy_lanes; ++input)
            for (int output = 0; output < decoy_lanes; ++output)
                mesh.jump({x, 4}, {x + 1, 4}, decoy_arrival + input, decoy_arrival + output, output + 1);
    for (int lane = 0; lane < decoy_lanes; ++lane)
        mesh.jump({11, 4}, sink_site, decoy_arrival + lane, decoy_grounding, 8);
    mesh.arc(sink_site, CB_NODE_DST, decoy_grounding, CB_NODE_LOCAL, secondary_local);
    Route expected{mesh.pin(source, output_local, true),
                   mesh.jump(source, {6, 5}, output_local, free_grounding, 8, true),
                   mesh.jump({6, 5}, {10, 5}, free_grounding, free_grounding, 8),
                   mesh.jump({10, 5}, sink_site, free_grounding, free_grounding, 8)};
    mesh.ground(expected, sink_site, free_grounding, secondary_local);
    mesh.finalize();
    mesh.store(incumbent, occupied);

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    const auto before = work(Engine::moving_trunk);
    std::string reason;
    const bool complete = router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(complete, reason);
    const auto expanded = work(Engine::moving_trunk) - before;
    require(expanded < pnr::route_detail::full_search_states_per_hop,
            "Moving reopened the placement scan after repacking the sink (" +
            std::to_string(expanded) + " reverse states)");
    require(sink.coord == sink_site && sink.pos == alternate_slot && driver.coord == source,
            "Moving did not route from the original driver to the alternate input pin");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(incumbent), occupied);
    require(router.pending_route_todo.empty(), "the rejected route queued its incumbent");
    mesh.audit();
}
// Keep enough work in the five-Tile probe to reach a later Grounding after repacking a sink.
// Called by runRoutingEngineRegression() for 8.55_moving_keeps_narrow_work_for_repacked_sink.

} // namespace routing_engines
