#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

namespace
{

void checkRemoteHeldOutput()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(22, 72);
    constexpr Coord driver{12, 69}, sink{12, 4}, parent_driver{13, 4};
    auto &from = mesh.cell(driver, "remote_driver", {{"O", true}});
    auto &held = mesh.cell(sink, "held_sink", {{"I0", false}, {"I1", false}});
    auto &parent_from = mesh.cell(parent_driver, "parent_driver", {{"O", true}});
    auto request = mesh.task(mesh.net(from, "O", held, "I0", "held_input"), from, held);
    const auto parent = mesh.task(mesh.net(parent_from, "O", held, "I1", "parent"),
                                  parent_from, held, "I1");
    const auto expected = mesh.line({driver, {12, 65}, {12, 61}, {12, 57}, {12, 53},
        {12, 49}, {12, 45}, {12, 41}, {5, 40}, {5, 36}, {5, 32}, {5, 28}, {5, 24},
        {5, 20}, {11, 16}, {12, 12}, {12, 8}, sink});
    constexpr int parent_arrival = 38;
    Route parent_route{mesh.pin(parent_driver, output_local, true),
        mesh.jump(parent_driver, sink, output_local, parent_arrival, 1, true)};
    mesh.ground(parent_route, sink, parent_arrival, secondary_local);
    mesh.finalize();
    mesh.store(parent, parent_route);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(&held);
    pnr::RouteDesign::ActiveRouteRequest enclosing(router, parent, true);
    require(router.reconnectPlacedConnection(request, MovingForwardProbe::protected_endpoint),
            "the held sink missed a remote placed route in the wider corridor");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_exit reason=disconnected_grounding");
    }), "the fixture did not exhaust the narrow Grounding component");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_wider_held_route") && event.contains("success=true");
    }), "the held sink did not complete during the ranked wider proof");
    require(enclosing.finish(true), "the held sink lost its already routed input");
    require(from.coord == driver && held.coord == sink && router.route_stats.preempt_success == 0,
            "the free wider route moved an endpoint or cut another route");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(parent), parent_route);
    mesh.audit();
}
// Reconnect a remote held input whose free route needs a wider detour after an ordinary Takeoff.
// Called by case793() alongside the nearby nested output fixture.

void checkNearbyNestedOutput()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord driver{7, 4}, sink{7, 5};
    constexpr Coord first_arrival{3, 4}, wide_arrival{0, 4}, relay_a{1, 6}, relay_b{4, 6};
    auto output = connection(mesh, driver, sink);
    const auto expected = mesh.line({driver, first_arrival, wide_arrival, relay_a, relay_b, sink});

    constexpr Coord parent_driver{7, 2}, parent_sink{8, 2};
    auto &parent_from = mesh.cell(parent_driver, "parent_driver", {{"O", true}});
    auto &parent_to = mesh.cell(parent_sink, "parent_sink", {{"I0", false}});
    auto &parent_net = mesh.net(parent_from, "O", parent_to, "I0", "parent");
    const auto parent = mesh.task(parent_net, parent_from, parent_to);
    const auto parent_route = mesh.line({parent_driver, parent_sink});
    mesh.finalize();
    mesh.store(parent, parent_route);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(output.from);
    pnr::RouteDesign::ActiveRouteRequest enclosing(router, parent, true);
    require(router.reconnectPlacedConnection(output, MovingForwardProbe::before_endpoint_relocation),
            "the nested move did not reconnect its output at the placed sink through the wider JUMP");
    require(enclosing.finish(true), "the enclosing trunk lost its completed route");
    require(output.from->coord == driver && output.to->coord == sink,
            "the fixed reconnection changed either placement");
    expectPath(mesh.route(output), expected);
    expectPath(mesh.route(parent), parent_route);
    require(router.route_stats.preempt_success == 0, "the free reconnection tried to take another route");
    mesh.audit();
}
// Reconnect a moved driver's output at the existing sink through a free JUMP in the wider corridor.
// Called by case793() alongside the remote held output fixture.

} // namespace

void case793()
{
    checkNearbyNestedOutput();
    checkRemoteHeldOutput();
}
// Check nearby and remote nested outputs against the existing wider corridor.
// Called by runRoutingEngineRegression() for 7.93_moving_reconnects_nested_output_in_wider_corridor.

} // namespace routing_engines
