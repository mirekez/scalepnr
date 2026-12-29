#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

namespace
{

enum class RemoteTakeoff { free, replaceable, blocked };

enum class RemoteSink { held, movable };

void checkRemoteOutput(RemoteTakeoff takeoff, RemoteSink mode)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(22, 72);
    constexpr Coord driver{12, 69}, sink{12, 4}, parent_driver{13, 4};
    auto &from = mesh.cell(driver, "remote_driver", {{"O", true}});
    auto &held = mesh.cell(sink, "held_sink", {{"I0", false}, {"I1", false}});
    auto &parent_from = mesh.cell(parent_driver, "parent_driver", {{"O", true}});
    auto request = mesh.task(mesh.net(from, "O", held, "I0", "held_input"), from, held);
    const bool displaced = mode == RemoteSink::movable;
    constexpr Coord independent_sink{14, 4};
    auto &parent_to = displaced
        ? mesh.cell(independent_sink, "parent_sink", {{"I0", false}})
        : held;
    const auto parent_port = displaced ? "I0" : "I1";
    const auto parent = mesh.task(mesh.net(parent_from, "O", parent_to, parent_port, "parent"),
                                  parent_from, parent_to, parent_port);
    const auto expected = mesh.line({driver, {12, 65}, {12, 61}, {12, 57}, {12, 53},
        {12, 49}, {12, 45}, {12, 41}, {5, 40}, {5, 36}, {5, 32}, {5, 28}, {5, 24},
        {5, 20}, {11, 16}, {12, 12}, {12, 8}, sink});
    constexpr int parent_arrival = 38;
    Route parent_route;
    if (displaced)
        parent_route = mesh.line({parent_driver, independent_sink});
    else
    {
        parent_route = {mesh.pin(parent_driver, output_local, true),
            mesh.jump(parent_driver, sink, output_local, parent_arrival, 1, true)};
        mesh.ground(parent_route, sink, parent_arrival, secondary_local);
    }
    std::optional<Task> incumbent;
    Route incumbent_route, bypass_route;
    if (takeoff != RemoteTakeoff::free)
    {
        constexpr Coord incumbent_driver{11, 70}, first_arrival{12, 65}, incumbent_sink{13, 63}, bypass{13, 69};
        constexpr int incumbent_entry = 88, incumbent_exit = 90;
        incumbent = connection(mesh, incumbent_driver, incumbent_sink);
        incumbent_route = {mesh.pin(incumbent_driver, output_local, true),
            mesh.jump(incumbent_driver, driver, output_local, incumbent_entry, 0, true),
            mesh.jump(driver, first_arrival, incumbent_entry, anchor_node, expected[1].jump & 15),
            mesh.jump(first_arrival, incumbent_sink, anchor_node, incumbent_exit)};
        mesh.ground(incumbent_route, incumbent_sink, incumbent_exit);
        if (takeoff == RemoteTakeoff::replaceable)
        {
            bypass_route = {incumbent_route[0], incumbent_route[1],
                mesh.jump(driver, bypass, incumbent_entry), mesh.jump(bypass, incumbent_sink, anchor_node, incumbent_exit)};
            mesh.ground(bypass_route, incumbent_sink, incumbent_exit);
        }
    }
    mesh.finalize();
    mesh.store(parent, parent_route);
    if (incumbent)
        mesh.store(*incumbent, incumbent_route);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(displaced ? &from : &held);
    pnr::RouteDesign::ActiveRouteRequest enclosing(router, parent, true);
    const auto probe = displaced ? MovingForwardProbe::displaced_output_trunk
                                 : MovingForwardProbe::protected_endpoint;
    const bool complete = router.reconnectPlacedConnection(request, probe);
    require(complete == (takeoff != RemoteTakeoff::blocked),
            complete ? "the wider route cut an incumbent without a replacement"
                     : displaced ? "the displaced output missed its remote placed route in the wider corridor"
                                 : "the held sink missed its remote placed route in the wider corridor");
    if (takeoff == RemoteTakeoff::free)
    {
        require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
        {
            return event.contains("phase=source_exit reason=disconnected_landing");
        }), "the fixture did not exhaust the narrow Landing component");
    }
    else
    {
        if (!displaced)
            require(std::ranges::any_of(router.failure_decisions, [&](const auto &event)
            {
                return event.contains("phase=source_wider_occupied_takeoff") &&
                       event.contains(complete ? "success=true" : "success=false");
            }), "the wider occupied Takeoff did not check the incumbent");
        expectPath(mesh.route(*incumbent), complete ? bypass_route : incumbent_route);
    }
    require(enclosing.finish(true), "the enclosing move lost its already routed connection");
    require(from.coord == driver && held.coord == sink &&
            router.route_stats.preempt_success == (takeoff == RemoteTakeoff::replaceable ? 1 : 0),
            "the wider route moved an endpoint or cut an unexpected route");
    if (complete)
        expectPath(mesh.route(request), expected);
    expectPath(mesh.route(parent), parent_route);
    mesh.audit();
}
// Reconnect a held input or displaced output through a remote wider detour.
// Called by case793() with a held sink or an independent completed parent.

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

void checkDisplacedOutputWithWiderFirstJump()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord driver{7, 7}, sink{7, 1};
    auto output = connection(mesh, driver, sink);
    const auto expected = mesh.line({driver, {1, 8}, {1, 2}, sink});
    auto &parent_from = mesh.cell({7, 8}, "parent_driver", {{"O", true}});
    auto &parent_to = mesh.cell({8, 8}, "parent_sink", {{"I0", false}});
    const auto parent = mesh.task(mesh.net(parent_from, "O", parent_to, "I0", "parent"),
                                  parent_from, parent_to);
    const auto parent_route = mesh.line({{7, 8}, {8, 8}});
    mesh.finalize();
    mesh.store(parent, parent_route);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(output.from);
    pnr::RouteDesign::ActiveRouteRequest enclosing(router, parent, true);
    require(router.reconnectPlacedConnection(output, MovingForwardProbe::displaced_output_trunk),
            "the displaced trunk missed a free wider first JUMP to its placed sink");
    require(enclosing.finish(true), "the enclosing move lost its completed trunk");
    require(output.from->coord == driver && output.to->coord == sink &&
                router.route_stats.preempt_success == 0,
            "the free reconnect moved an endpoint or cut another route");
    expectPath(mesh.route(output), expected);
    expectPath(mesh.route(parent), parent_route);
    mesh.audit();
}
// Reconnect a displaced trunk when its only Takeoff must leave the ordinary bounds.
// Called by case793() for a placed sink six Tiles from the moved driver.

} // namespace

void case793()
{
    checkNearbyNestedOutput();
    checkDisplacedOutputWithWiderFirstJump();
    checkRemoteOutput(RemoteTakeoff::free, RemoteSink::held);
    checkRemoteOutput(RemoteTakeoff::replaceable, RemoteSink::held);
    checkRemoteOutput(RemoteTakeoff::blocked, RemoteSink::held);
    checkRemoteOutput(RemoteTakeoff::blocked, RemoteSink::movable);
    checkRemoteOutput(RemoteTakeoff::replaceable, RemoteSink::movable);
}
// Check the occupied Takeoff with and without a bypass for held and movable sinks.
// Called by runRoutingEngineRegression() for 7.93_moving_reconnects_nested_output_in_wider_corridor.

} // namespace routing_engines
