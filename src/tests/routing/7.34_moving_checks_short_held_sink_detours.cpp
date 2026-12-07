#include "Mesh.h"

namespace routing_engines
{

static void checksReachableShortDetour()
{
    Mesh mesh;
    const Coord source{0, 0}, sibling_tile{0, 1}, sink{9, 0}, downstream{9, 1};
    auto &driver = mesh.cell(source, "moved_driver", {{"O", true}});
    auto &sibling = mesh.cell(sibling_tile, "sibling_sink", {{"I0", false}});
    auto &held = mesh.cell(sink, "held_sink", {{"I0", false}, {"O", true}});
    auto &consumer = mesh.cell(downstream, "request_sink", {{"I0", false}});
    auto &signal = mesh.net(driver, "O", sibling, "I0", "held_sink_detour");
    mesh.net(driver, "O", held, "I0", "held_sink_detour");
    auto &request_signal = mesh.net(held, "O", consumer, "I0", "enclosing_request");
    const auto seed = mesh.task(signal, driver, sibling);
    const auto request = mesh.task(request_signal, held, consumer);
    auto branch = mesh.task(signal, driver, held);
    branch.fanout = true;
    const auto seed_path = mesh.line({source, sibling_tile});
    const auto request_path = mesh.line({sink, downstream});
    const auto expected = mesh.line({source, {0, 4}, {4, 4}, {8, 4}, sink});

    constexpr std::array corridor{
        Coord{1, 0}, Coord{2, 0}, Coord{3, 0}, Coord{4, 0}, Coord{5, 0}, Coord{6, 0},
        Coord{7, 0}, Coord{8, 0}, Coord{8, 1}, Coord{7, 1}, Coord{6, 1}, Coord{5, 1},
        Coord{4, 1}, Coord{3, 1}, Coord{2, 1}, Coord{1, 1}, Coord{1, 2}, Coord{2, 2},
        Coord{3, 2}, Coord{4, 2}, Coord{5, 2}, Coord{6, 2}, Coord{7, 2}, Coord{8, 2},
    };
    constexpr int alternate_arrival = 33;
    mesh.jump(source, corridor.front(), output_local, landing_node, 0, true);
    for (size_t i = 1; i < corridor.size(); ++i)
        for (int dst : {landing_node, alternate_arrival})
        {
            mesh.jump(corridor[i - 1], corridor[i], dst);
            mesh.jump(corridor[i - 1], corridor[i], dst, alternate_arrival, 1);
        }
    mesh.finalize();
    mesh.store(seed, seed_path);
    mesh.store(request, request_path);

    auto &router = mesh.router;
    router.moving_stage = true;
    pnr::RouteDesign::ActiveRouteRequest enclosing_move(router, request, true);
    std::vector outputs{branch};
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    const auto before = work(Engine::moving_destination);
    const bool complete = router.rerouteMovedOutputs(outputs, &reason, failure);
    require(complete, reason);
    require(work(Engine::moving_destination) - before < 5000,
            "the short driver detour was delayed by the disconnected corridor");
    require(enclosing_move.finish(true) && driver.coord == source && held.coord == sink,
            "the displaced Fanout changed a held endpoint");
    expectPath(mesh.route(seed), seed_path);
    expectPath(mesh.route(request), request_path);
    expectPath(mesh.route(branch), expected);
    mesh.audit();
}
// Route a displaced Fanout through a short driver detour past a preferred disconnected exit.
// Called by case734().
// Walk the corridor in order to connect both physical DST lanes to each following Crossbar.

static void skipsUnreachableShortDetour()
{
    Mesh mesh(10, 18);
    const Coord source{0, 0}, sibling_tile{1, 0}, sink{0, 17}, downstream{1, 17};
    auto &driver = mesh.cell(source, "remote_driver", {{"O", true}});
    auto &sibling = mesh.cell(sibling_tile, "sibling_sink", {{"I0", false}});
    auto &held = mesh.cell(sink, "held_sink", {{"I0", false}, {"O", true}});
    auto &consumer = mesh.cell(downstream, "request_sink", {{"I0", false}});
    auto &signal = mesh.net(driver, "O", sibling, "I0", "remote_held_sink");
    mesh.net(driver, "O", held, "I0", "remote_held_sink");
    auto &request_signal = mesh.net(held, "O", consumer, "I0", "enclosing_request");
    const auto seed = mesh.task(signal, driver, sibling);
    const auto request = mesh.task(request_signal, held, consumer);
    auto branch = mesh.task(signal, driver, held);
    branch.fanout = true;
    const auto seed_path = mesh.line({source, sibling_tile});
    const auto request_path = mesh.line({sink, downstream});

    Route expected{mesh.pin(source, output_local, true)};
    for (int y = source.y; y < sink.y; ++y)
    {
        const bool takeoff = y == source.y;
        expected.push_back(mesh.jump({source.x, y}, {source.x, y + 1},
                                     takeoff ? output_local : landing_node, landing_node, 0, takeoff));
    }

    mesh.ground(expected, sink, landing_node);
    mesh.finalize();
    mesh.store(seed, seed_path);
    mesh.store(request, request_path);

    auto &router = mesh.router;
    router.backwardResolveIndex(sink, 18);
    require(router.docking_resolved_arcs.jumps_stay_on_indexed_tiles &&
                router.docking_resolved_arcs.maximum_jump_span.y == 1,
            "the fixture must resolve only unit vertical JUMPs");
    router.moving_stage = true;
    pnr::RouteDesign::ActiveRouteRequest enclosing_move(router, request, true);
    std::vector outputs{branch};
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    require(router.rerouteMovedOutputs(outputs, &reason, failure), reason);
    const auto began = [&](std::string_view phase)
    {
        return std::ranges::any_of(router.failure_decisions, [&](const auto &event)
        {
            return event.contains(phase) && event.contains("remote_held_sink");
        });
    };
    // Query the phase records for the specific displaced branch.
    // Called for each Takeoff phase asserted by this fixture.
    require(!began("CONNECTION_BEGIN phase=source_short_detour ") &&
                began("CONNECTION_BEGIN phase=source_exit "),
            "the held Fanout tried a ten-JUMP pass that could not reach Grounding");
    require(enclosing_move.finish(true) && driver.coord == source && held.coord == sink,
            "the displaced Fanout changed a held endpoint");
    expectPath(mesh.route(seed), seed_path);
    expectPath(mesh.route(request), request_path);
    expectPath(mesh.route(branch), expected);
    mesh.audit();
}
// Route the held Fanout through the ordinary pass when its short pass cannot approach the sink.
// Called by case734().
// Each unit JUMP in the corridor has a different physical departure Tile.

void case734()
{
    checksReachableShortDetour();
    skipsUnreachableShortDetour();
}
// Test both the short held-sink probe and the remote route that must bypass it.
// Called by runRoutingEngineRegression() for 7.34_moving_checks_short_held_sink_detours.

} // namespace routing_engines
