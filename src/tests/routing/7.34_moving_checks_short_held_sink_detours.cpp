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

static void checksBackwardTakeoffAtHeldSink(bool during_nested_trunk, bool needs_wider_overshoot = false,
                                           bool retain_trunk = true)
{
    Mesh mesh(32, 18);
    constexpr Coord source{4, 4}, landing{11, 4}, sibling_tile{4, 3};
    constexpr Coord sink{25, 10}, downstream{25, 11};
    auto &driver = mesh.cell(source, "moved_driver", {{"O", true}});
    auto &sibling = mesh.cell(sibling_tile, "sibling_sink", {{"I0", false}});
    auto &held = mesh.cell(sink, "held_sink", {{"I0", false}, {"O", true}});
    auto &consumer = mesh.cell(downstream, "request_sink", {{"I0", false}});
    auto &signal = mesh.net(driver, "O", sibling, "I0", "held_backward_takeoff");
    mesh.net(driver, "O", held, "I0", "held_backward_takeoff");
    auto &request_signal = mesh.net(held, "O", consumer, "I0", "enclosing_request");
    const auto seed = mesh.task(signal, driver, sibling);
    const auto request = mesh.task(request_signal, held, consumer);
    auto branch = mesh.task(signal, driver, held);
    branch.fanout = true;
    const auto seed_path = mesh.line({source, sibling_tile});
    const auto request_path = mesh.line({sink, downstream});
    const Coord turn = needs_wider_overshoot ? Coord{11, 16} : Coord{11, 8};
    const auto expected = mesh.line({source, landing, turn, {15, 9}, {17, 10}, {20, 10}, {23, 10}, sink});
    constexpr int lane_a = 90, lane_b = 91;
    mesh.jump(landing, {12, 4}, landing_node, lane_a);
    mesh.jump(landing, {12, 4}, landing_node, lane_b, 1);
    for (int x = 12; x < 22; ++x)
        for (int dst : {lane_a, lane_b})
        {
            mesh.jump({x, 4}, {x + 1, 4}, dst, lane_a);
            mesh.jump({x, 4}, {x + 1, 4}, dst, lane_b, 1);
        }
    mesh.arc({22, 4}, fpga::CB_NODE_DST, lane_a, fpga::CB_NODE_LOCAL, 181);
    mesh.arc({22, 4}, fpga::CB_NODE_DST, lane_b, fpga::CB_NODE_LOCAL, 182);
    mesh.finalize();
    if (retain_trunk)
        mesh.store(seed, seed_path);
    mesh.store(request, request_path);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.moving_trunks_stage = during_nested_trunk;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest enclosing_move(router, request, true);
    std::vector outputs{branch};
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    const auto before = work(Engine::moving_destination);
    const auto reverse_before = work(Engine::backward_join);
    const bool complete = router.rerouteMovedOutputs(outputs, &reason, failure);
    require(complete, "the protected connection did not finish: " + reason);
    const auto expanded = work(Engine::moving_destination) - before;
    require(expanded <= pnr::route_detail::fixed_trace_budget,
            "the held branch spent " + std::to_string(expanded) + " Forward states before its Backward Takeoff");
    require(work(Engine::backward_join) > reverse_before &&
                work(Engine::backward_join) - reverse_before <= pnr::route_detail::full_search_states_per_hop,
            "the Backward Takeoff exceeded its shared allowance");
    require(enclosing_move.finish(true) && driver.coord == source && held.coord == sink,
            "the Backward Takeoff changed a held placement");
    if (retain_trunk)
        expectPath(mesh.route(seed), seed_path);
    expectPath(mesh.route(request), request_path);
    expectPath(mesh.route(branch), expected);
    mesh.audit();
}
// Find a held Fanout from its Grounding before a disconnected corridor consumes Forward work.
// Called by case734() in Moving destinations and nested Moving Trunks, including after losing the first branch.
// Each Crossbar needs separate arcs for the two numeric decoy lanes.

static void skipsDisconnectedProtectedConnection(bool retain_trunk)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(36, 12);
    constexpr Coord source{3, 4}, sink{24, 5}, sibling_tile{3, 3};
    constexpr int lane_a = 90, lane_b = 91;
    auto task = connection(mesh, source, sink);
    mesh.jump(source, {4, 4}, output_local, lane_a, 0, true);
    for (int x = 4; x < 23; ++x)
        for (int dst : {lane_a, lane_b})
        {
            mesh.jump({x, 4}, {x + 1, 4}, dst, lane_a);
            mesh.jump({x, 4}, {x + 1, 4}, dst, lane_b, 1);
        }
    mesh.arc({23, 4}, CB_NODE_DST, lane_a, CB_NODE_LOCAL, 181);
    mesh.arc({23, 4}, CB_NODE_DST, lane_b, CB_NODE_LOCAL, 182);
    mesh.jump({24, 6}, sink, lane_a);
    Route ingress;
    mesh.ground(ingress, sink, landing_node);
    Task seed;
    Route seed_path;
    if (retain_trunk)
    {
        auto &sibling = mesh.cell(sibling_tile, "sibling_sink", {{"I0", false}});
        auto &signal = mesh.net(*task.from, "O", sibling, "I0", "signal");
        seed = mesh.task(signal, *task.from, sibling);
        seed_path = mesh.line({source, sibling_tile});
        task.fanout = true;
    }
    mesh.finalize();
    if (retain_trunk)
        mesh.store(seed, seed_path);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.moving_trunks_stage = retain_trunk;
    router.route_preemption_enabled = retain_trunk;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    const auto before = work(Engine::moving_destination);
    require(!traceMovingConnection(router, task, false, MovingForwardProbe::protected_endpoint),
            "the protected connection crossed disconnected components");
    const auto expanded = work(Engine::moving_destination) - before;
    require(expanded <= fixed_trace_budget,
            "the disconnected protected connection used " + std::to_string(expanded) + " Forward states");
    if (retain_trunk)
        expectPath(mesh.route(seed), seed_path);
    mesh.audit();
}
// Reject a protected connection whose free Grounding cannot reach its driver or sibling trunk.
// Called by case734() with a large driver component and a small separate sink component.
// Each Tile in the driver corridor needs separate physical arcs for both numeric lanes.

static void checkNearbyProtectedTakeoff()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord driver{7, 6}, sink{3, 3}, downstream{3, 2};
    auto &source = mesh.cell(driver, "protected_driver", {{"O", true}});
    auto &owner = mesh.cell(sink, "held_parent", {{"I0", false}, {"O", true}});
    auto &input_signal = mesh.net(source, "O", owner, "I0", "held_input");
    auto input = mesh.task(input_signal, source, owner);
    input.fanout = true;
    auto &consumer = mesh.cell(downstream, "parent_output", {{"I0", false}});
    auto &signal = mesh.net(owner, "O", consumer, "I0", "enclosing_request");
    const auto request = mesh.task(signal, owner, consumer);
    const auto request_path = mesh.line({sink, downstream});
    const auto expected = mesh.line({driver, {3, 6}, {3, 8}, {4, 9}, {7, 9}, {7, 3}, sink});
    const auto blocked = mesh.jump(driver, sink, output_local, 80, 3, true);
    mesh.arc(sink, CB_NODE_DST, 80, CB_NODE_LOCAL, input_local);
    const auto victim = occupyJump(mesh, blocked);
    mesh.finalize();
    mesh.store(request, request_path);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest enclosing_move(router, request, true);
    require(traceMovingConnection(router, input, true, MovingForwardProbe::protected_endpoint),
            "the nearby protected input missed the free six-JUMP Takeoff");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_backward ") && event.contains("success=true");
    }), "the nearby protected input skipped the bounded Backward Takeoff");
    // Verify the fixed-endpoint proof completed.
    // Called by any_of() for the recorded Moving decisions.
    require(std::ranges::none_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_BEGIN phase=source_exit ");
    }), "the nearby protected input started Forward tracing before its free proof");
    // Detect a Forward source trace that would spend work before the Backward proof.
    // Called by none_of() for the recorded Moving decisions.
    require(router.route_stats.preempt_success == 0 && enclosing_move.finish(true),
            "the nearby protected Takeoff displaced a live route");
    expectPath(mesh.route(input), expected);
    expectPath(mesh.route(request), request_path);
    expectPath(mesh.route(victim.task), victim.original);
    mesh.audit();
}
// Join the nearby protected driver through a free detour when the direct Takeoff is occupied.
// Called by case734() for a held input without a retained branch.

void case734()
{
    checksReachableShortDetour();
    skipsUnreachableShortDetour();
    checksBackwardTakeoffAtHeldSink(false);
    checksBackwardTakeoffAtHeldSink(true);
    checksBackwardTakeoffAtHeldSink(true, true);
    checksBackwardTakeoffAtHeldSink(true, true, false);
    skipsDisconnectedProtectedConnection(false);
    skipsDisconnectedProtectedConnection(true);
    checkNearbyProtectedTakeoff();
}
// Test the short held-sink probe, remote bypass, and Backward Takeoff in both Moving modes.
// Called by runRoutingEngineRegression() for 7.34_moving_checks_short_held_sink_detours.

} // namespace routing_engines
