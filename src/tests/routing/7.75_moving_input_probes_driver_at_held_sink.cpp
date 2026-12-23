#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

namespace
{

void checkHeldInputTakeoff(Coord driver_tile, bool packed_sink = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord branch_tile{8, 2}, sibling_tile{9, 2};
    constexpr Coord sink_tile{7, 9}, consumer_tile{8, 9};
    auto &driver = mesh.cell(driver_tile, "placed_driver", {{"O", true}});
    auto &sibling = mesh.cell(sibling_tile, "placed_sibling", {{"I0", false}});
    auto &sink = mesh.cell(sink_tile, "moved_sink", {{"I0", false}, {"O", true}});
    auto &consumer = mesh.cell(consumer_tile, "placed_consumer", {{"I0", false}});
    auto &signal = mesh.net(driver, "O", sibling, "I0", "held_input_detour");
    mesh.net(driver, "O", sink, "I0", "held_input_detour");
    auto *owner = &sink;
    if (packed_sink)
    {
        owner = &mesh.cell(sink_tile, "packed_sink_owner", {{"I0", false}, {"O", true}},
                           false, "MUXF7", 9);
        mesh.net(sink, "O", *owner, "I0", "packed_connection").void_net = true;
        auto &tile = mesh.tile(sink_tile);
        tile.tile_type->pin_map.output_nodes[tile.getNodeNum("MUXF7", "O", 9)].setBit(output_local);
    }

    auto &output = mesh.net(*owner, "O", consumer, "I0", "enclosing_route");
    const auto seed = mesh.task(signal, driver, sibling);
    const auto request = mesh.task(output, *owner, consumer);
    auto input = mesh.task(signal, driver, sink);
    input.fanout = true;
    const auto retained = mesh.line({driver_tile, branch_tile, sibling_tile});
    const auto trigger = mesh.line({sink_tile, consumer_tile});
    const auto expected = mesh.line({driver_tile, {1, 1}, {0, 3}, {0, 9}, sink_tile},
                                    output_local, input_local, 2);
    const bool remote_driver = sink_tile.y - driver_tile.y > ROUTE_DIRECTION_SWITCH_DISTANCE;
    if (remote_driver)
    {
        mesh.jump({4, 9}, sink_tile, 190, 90, 6, true);
        mesh.arc(sink_tile, CB_NODE_DST, 90, CB_NODE_JOINT, 220);
        mesh.arc(sink_tile, CB_NODE_JOINT, 220, CB_NODE_JOINT, 230);
        constexpr int first_joint = 240;
        constexpr int end_joint = first_joint + full_search_states_per_hop;
        for (int joint = first_joint; joint < end_joint; ++joint)
        {
            mesh.arc(sink_tile, CB_NODE_JOINT, 230, CB_NODE_JOINT, joint);
            mesh.arc(sink_tile, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);
        }
    }
    mesh.finalize();
    mesh.store(seed, retained);
    mesh.store(request, trigger);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(owner);
    pnr::RouteDesign::ActiveRouteRequest enclosing_move(router, request, true);
    std::vector inputs{input};
    std::string reason;
    const bool complete = router.moveInputSources(inputs, &reason);
    require(complete, reason);
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_END phase=source_backward ") &&
               event.contains("held_input_detour") && event.contains("wide_takeoff=true") &&
               event.contains("success=true");
    }), "the held input skipped the free Backward Takeoff in its placed probe");
    if (remote_driver)
    {
        const std::string spent = "states_used=" + std::to_string(full_search_states_per_hop) + ' ';
        require(std::ranges::any_of(router.failure_decisions, [&](const auto &event)
        {
            return event.contains("phase=nearby_retained_landing ") && event.contains(spent) &&
                   event.contains("success=false");
        }), "the remote input did not exhaust its nearby Landing work");
        // Confirm that the disconnected JOINT chains exhaust the nearby Landing work.
        // Called by any_of() on the held input's decisions.
        require(std::ranges::none_of(router.failure_decisions, [](const auto &event)
        {
            return event.contains("held_input_detour") &&
                   (event.contains("CONNECTION_BEGIN phase=retained_tree ") ||
                    event.contains("CONNECTION_BEGIN phase=source_exit "));
        }), "the held remote input started deeper Forward search before the wider proof");
        // Detect a deeper Forward trace before the wider proof for the held input.
        // Called by none_of() on the held input's decisions.
    }
    require(enclosing_move.finish(true) && driver.coord == driver_tile && sink.coord == sink_tile,
            "reconnecting the input changed an endpoint of the placed connection");
    expectPath(mesh.route(input), expected);
    expectPath(mesh.route(seed), retained);
    expectPath(mesh.route(request), trigger);
    mesh.audit();
}
// Route a moved sink's input through a wider Takeoff, including after nearby Landing exhausts.
// Called by case775() at five and six Tiles from the sink and for a held cluster.

} // namespace

void case775()
{
    checkHeldInputTakeoff({8, 4});
    checkHeldInputTakeoff({8, 3});
    checkHeldInputTakeoff({8, 4}, true);
}
// Exercise the wider Takeoff on both sides of the direction-switch distance.
// Called by runRoutingEngineRegression() for 7.75_moving_input_probes_driver_at_held_sink.

} // namespace routing_engines
