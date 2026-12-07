#include "Mesh.h"

namespace routing_engines
{
namespace
{

void checkHeldShortReturn(int detour_column, bool direct_return, bool should_route)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver_tile{8, 4}, sink_tile{8, 5};
    constexpr Coord sibling_tile{9, 4}, receiving_tile{8, 6}, additional_tile{3, 5};
    const Coord detour_tile{detour_column, 5};
    constexpr int approach_dst = 71, return_dst = 72, relay = 12, terminal = 13;

    auto &driver = mesh.cell(driver_tile, "driver", {{"O", true}});
    auto &sibling = mesh.cell(sibling_tile, "sibling", {{"I0", false}});
    auto &held = mesh.cell(sink_tile, "held", {{"I0", false}, {"O", true}});
    auto &consumer = mesh.cell(receiving_tile, "consumer", {{"I0", false}});
    auto &net = mesh.net(driver, "O", sibling, "I0", "held_fanout");
    mesh.net(driver, "O", held, "I0", "held_fanout");
    auto &enclosing = mesh.net(held, "O", consumer, "I0", "enclosing_request");
    const auto seed = mesh.task(net, driver, sibling);
    const auto request = mesh.task(enclosing, held, consumer);
    auto output = mesh.task(net, driver, held);
    output.fanout = true;
    const auto seed_path = mesh.line({driver_tile, sibling_tile});
    const auto request_path = mesh.line({sink_tile, receiving_tile});

    Route expected{mesh.pin(driver_tile, output_local, true),
                   mesh.jump(driver_tile, detour_tile, output_local, approach_dst, 0, true)};
    if (direct_return)
        expected.push_back(mesh.jump(detour_tile, sink_tile, approach_dst, return_dst, 0, false, relay));
    else
    {
        mesh.jump(detour_tile, additional_tile, approach_dst, approach_dst, 0, false, relay);
        mesh.jump(additional_tile, sink_tile, approach_dst, return_dst);
    }

    mesh.ground(expected, sink_tile, return_dst, input_local, terminal);
    mesh.finalize();
    mesh.store(seed, seed_path);
    mesh.store(request, request_path);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest enclosing_move(router, request, true);
    std::vector outputs{output};
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    const bool connected = router.rerouteMovedOutputs(outputs, &reason, failure);
    require(connected == should_route, reason.empty() ? "unexpected held reconnection" : reason);
    require(enclosing_move.finish(connected) == connected, "enclosing route changed success");
    require(driver.coord == driver_tile && held.coord == sink_tile, "held placement changed");
    require(router.route_stats.preempt_success == 0, "the held output preempted a live route");
    if (connected)
        expectPath(mesh.route(output), expected);
    expectPath(mesh.route(seed), seed_path);
    expectPath(mesh.route(request), request_path);
    mesh.audit();
}
// Check an exact two-JUMP route for a held sink and reject returns beyond either bound.
// Called by case762() for the accepted path and both rejection controls.

} // namespace

void case762()
{
    checkHeldShortReturn(2, true, true);
    checkHeldShortReturn(2, false, false);
    checkHeldShortReturn(1, true, false);
}
// Check the held sink return through the production Moving output reconnection.
// Called by runRoutingEngineRegression() for 7.62_moving_grounds_held_sink_after_long_jump.

} // namespace routing_engines
