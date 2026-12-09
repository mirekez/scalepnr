#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

static void checkDisplacedTakeoffIsTriedOnce()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord driver{1, 1}, sink{8, 1}, sibling{8, 0}, parent_tile{0, 1};
    constexpr int alternate_local = 11;
    auto &source = mesh.cell(driver, "repeat_driver", {{"I0", false}, {"O", true}});
    auto &load = mesh.cell(sink, "repeat_sink", {{"I0", false}});
    auto &stable = mesh.cell(sibling, "repeat_sibling", {{"I0", false}});
    auto &parent_driver = mesh.cell(parent_tile, "repeat_parent", {{"O", true}});
    auto &signal = mesh.net(source, "O", stable, "I0", "repeated_wider_takeoff");
    mesh.net(source, "O", load, "I0", "repeated_wider_takeoff");
    auto &trigger = mesh.net(parent_driver, "O", source, "I0", "enclosing_move");
    const auto retained = mesh.task(signal, source, stable);
    const auto parent = mesh.task(trigger, parent_driver, source);
    auto request = mesh.task(signal, source, load);
    request.fanout = true;
    const auto trunk = mesh.line({driver, sink, sibling});
    const auto trigger_route = mesh.line({parent_tile, driver});

    auto &source_tile = mesh.tile(driver);
    source_tile.tile_type->pin_map.output_nodes[source_tile.getNodeNum("LUT6", "O", 3)].setBit(alternate_local);
    source_tile.cb_type->local_output_nodes.setBit(alternate_local);
    constexpr Coord wide_landing{1, 7};
    mesh.jump(driver, wide_landing, alternate_local, landing_node, 1, true);
    mesh.arc(wide_landing, CB_NODE_DST, landing_node, CB_NODE_LOCAL, 190);

    // Give Grounding free alternatives that cannot reach either driver LOCAL.
    constexpr int decoy_landing_base = 70, lane_base = 100, lanes = 15;
    mesh.arc(sink, CB_NODE_JOINT, 61, CB_NODE_JOINT, 62);
    mesh.arc(sink, CB_NODE_JOINT, 62, CB_NODE_JOINT, 63);
    mesh.arc(sink, CB_NODE_JOINT, 63, CB_NODE_LOCAL, input_local);
    for (int row = 1; row <= 5; ++row)
    {
        const Coord approach{7, row};
        const int landing = decoy_landing_base + row;
        const auto exit = mesh.jump(approach, sink, lane_base, landing, 1);
        mesh.arc(sink, CB_NODE_DST, landing, CB_NODE_JOINT, 61);
        for (int lane = 0; lane < lanes; ++lane)
        {
            mesh.arc(approach, CB_NODE_DST, lane_base + lane, CB_NODE_SRC, exit.jump);
            for (int x = 3; x < approach.x; ++x)
            {
                const auto edge = mesh.jump({x, row}, {x + 1, row}, lane_base, lane_base + lane, lane);
                for (int arrival = 1; arrival < lanes; ++arrival)
                    mesh.arc({x, row}, CB_NODE_DST, lane_base + arrival, CB_NODE_SRC, edge.jump);
            }

        }

    }

    for (int joint = 300; joint < 2500; ++joint)
    {
        mesh.arc(sink, CB_NODE_DST, decoy_landing_base + 1, CB_NODE_JOINT, joint);
        mesh.arc(sink, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);
    }
    mesh.finalize();
    mesh.store(retained, trunk);
    mesh.store(parent, trigger_route);
    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(&source);
    pnr::RouteDesign::ActiveRouteRequest enclosing(router, parent, true);
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    require(!active.finish(traceMovingConnection(router, request, true,
                                                MovingForwardProbe::before_endpoint_relocation)),
            "the blocked placed Fanout acquired a route");
    const auto full_allowance = std::format("states_used={} ", full_search_states_per_hop);
    const auto wider = std::ranges::count_if(router.failure_decisions, [&](const auto &event)
    {
        if (!event.contains("phase=source_backward ") || !event.contains("wide_takeoff=true "))
            return false;
        require(event.contains(full_allowance) && event.contains("success=false"),
                "the wider probe did not exhaust its allowance");
        return true;
    });
    require(wider == 1, std::format("the displaced Fanout ran {} wider probes", wider));
    expectPath(mesh.route(retained), trunk);
    expectPath(mesh.route(parent), trigger_route);
    mesh.audit();
}
// Check that a displaced Fanout runs its full wider Takeoff only once.
// Called by case778() with a retained sink-Crossbar DST and a disconnected driver exit.

void case778()
{
    checkDisplacedTakeoffIsTriedOnce();
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord driver_tile{1, 1}, sink_tile{1, 2}, sibling_tile{0, 0};
    constexpr Coord parent_tile{2, 1};
    auto &driver = mesh.cell(driver_tile, "moved_driver", {{"I0", false}, {"O", true}});
    auto &sink = mesh.cell(sink_tile, "output_sink", {{"I0", false}});
    auto &sibling = mesh.cell(sibling_tile, "routed_sibling", {{"I0", false}});
    auto &parent_driver = mesh.cell(parent_tile, "parent_driver", {{"O", true}});
    auto &signal = mesh.net(driver, "O", sibling, "I0", "displaced_output");
    mesh.net(driver, "O", sink, "I0", "displaced_output");
    auto &parent_signal = mesh.net(parent_driver, "O", driver, "I0", "moving_input");
    const auto retained = mesh.task(signal, driver, sibling);
    const auto parent = mesh.task(parent_signal, parent_driver, driver);
    auto output = mesh.task(signal, driver, sink);
    output.fanout = true;
    const auto trunk = mesh.line({driver_tile, {0, 1}, sibling_tile});
    const auto trigger = mesh.line({parent_tile, driver_tile});
    const auto expected = mesh.line({driver_tile, {1, 8}, {2, 8}, {7, 6}, {6, 3}, sink_tile});
    mesh.finalize();
    mesh.store(retained, trunk);
    mesh.store(parent, trigger);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(&driver);
    pnr::RouteDesign::ActiveRouteRequest enclosing_move(router, parent, true);
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::vector<Task> outputs{output};
    std::string reason;
    const bool complete = router.rerouteMovedOutputs(outputs, &reason, failure);
    require(complete, reason);
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_END phase=source_backward ") &&
               event.contains("displaced_output") && event.contains("wide_takeoff=true") &&
               event.contains("success=true");
    }), "the displaced Fanout skipped the free wider Takeoff in its placed probe");
    require(enclosing_move.finish(true) && driver.coord == driver_tile && sink.coord == sink_tile,
            "reconnecting the displaced Fanout changed a placement");
    expectPath(mesh.route(output), expected);
    expectPath(mesh.route(retained), trunk);
    expectPath(mesh.route(parent), trigger);
    mesh.audit();
}
// Verify a working wider Takeoff and a failed wider probe that returns after one attempt.
// Called by runRoutingEngineRegression() for 7.78_moving_probes_wider_displaced_output.

} // namespace routing_engines
