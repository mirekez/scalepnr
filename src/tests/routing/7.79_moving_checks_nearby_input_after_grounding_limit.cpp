#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case779()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord driver_tile{3, 5}, sink_tile{7, 5}, sibling_tile{2, 4};
    constexpr Coord consumer_tile{8, 4}, disconnected_landing{4, 4};
    auto &driver = mesh.cell(driver_tile, "input_driver", {{"O", true}});
    auto &sink = mesh.cell(sink_tile, "moved_sink", {{"I0", false}, {"O", true}});
    auto &sibling = mesh.cell(sibling_tile, "routed_sibling", {{"I0", false}});
    auto &consumer = mesh.cell(consumer_tile, "output_consumer", {{"I0", false}});
    auto &signal = mesh.net(driver, "O", sibling, "I0", "moved_input");
    mesh.net(driver, "O", sink, "I0", "moved_input");
    auto &output_signal = mesh.net(sink, "O", consumer, "I0", "output_signal");
    const auto retained = mesh.task(signal, driver, sibling);
    const auto enclosing = mesh.task(output_signal, sink, consumer);
    auto input = mesh.task(signal, driver, sink);
    input.fanout = true;
    const auto trunk = mesh.line({driver_tile, {3, 4}, sibling_tile});
    const auto trigger = mesh.line({sink_tile, consumer_tile});
    const auto expected = mesh.line({driver_tile, {4, 5}, {5, 6}, {6, 6}, {7, 6}, sink_tile});

    for (int lane = 0; lane < 8; ++lane)
    {
        mesh.jump(driver_tile, disconnected_landing, output_local, 80 + lane, lane, true);
        mesh.jump(disconnected_landing, {5, 4}, 80 + lane, 97);
    }
    mesh.jump({7, 7}, sink_tile, 190, 90, 6, true);
    mesh.arc(sink_tile, CB_NODE_DST, 90, CB_NODE_JOINT, 220);
    mesh.arc(sink_tile, CB_NODE_JOINT, 220, CB_NODE_JOINT, 230);
    for (int joint = 240; joint < 1000; ++joint)
    {
        mesh.arc(sink_tile, CB_NODE_JOINT, 230, CB_NODE_JOINT, joint);
        mesh.arc(sink_tile, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);
    }
    mesh.finalize();
    mesh.store(retained, trunk);
    mesh.store(enclosing, trigger);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(&sink);
    pnr::RouteDesign::ActiveRouteRequest move(router, enclosing, true);
    std::vector<Task> inputs{input};
    std::string reason;
    const bool complete = router.moveInputSources(inputs, &reason);
    require(complete, reason);
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_exit ") && event.contains("docking_left=0 ") &&
               event.contains("success=false");
    }), "the placed Forward trace did not exhaust its Grounding allowance");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_backward ") && event.contains("wide_takeoff=false ") &&
               event.contains("success=true");
    }), "the moved input skipped the free Backward proof at the current driver");
    require(move.finish(true) && driver.coord == driver_tile && sink.coord == sink_tile,
            "reconnecting the moved input changed a placement");
    expectPath(mesh.route(input), expected);
    expectPath(mesh.route(retained), trunk);
    expectPath(mesh.route(enclosing), trigger);
    mesh.audit();
}
// Reconnect a moved input at its nearby driver after the Forward Grounding allowance runs out.
// Called by runRoutingEngineRegression() for 7.79_moving_checks_nearby_input_after_grounding_limit.

} // namespace routing_engines
