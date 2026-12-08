#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{
namespace
{

void checkPlacedFanoutSource(bool source_reachable, int takeoff_local = output_local)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{0, 4}, branch{2, 4}, sibling{2, 2}, sink{9, 4};
    constexpr Coord takeoff{3, 5}, relay{7, 5}, isolated{8, 3};
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, branch, sibling});
    auto &driver_tile = mesh.tile(driver);
    driver_tile.tile_type->pin_map.output_nodes[
        driver_tile.getNodeNum("LUT6", "O", request.from->pos)].setBit(takeoff_local);
    Route alternate{mesh.pin(driver, takeoff_local, true),
                    mesh.jump(driver, takeoff, takeoff_local, landing_node, 2, true),
                    mesh.jump(takeoff, relay, landing_node)};
    if (source_reachable)
    {
        alternate.push_back(mesh.jump(relay, sink, landing_node));
        mesh.ground(alternate, sink, landing_node);
    }
    else
    {
        mesh.arc(relay, CB_NODE_DST, landing_node, CB_NODE_LOCAL, 100);
        mesh.jump(isolated, sink, output_local, landing_node, 4, true);
        mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_LOCAL, input_local);
    }
    mesh.finalize();
    mesh.store(trunk_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    const bool routed = active.finish(pnr::route_detail::traceMovingConnection(router, request));
    const bool source_traced_forward = std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_BEGIN phase=source_exit");
    });
    // Record whether Moving searched from the fixed driver after testing Grounding.
    // Called by any_of() for the request's recorded connection events.
    const bool source_traced_backward = std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_END phase=source_backward") && event.contains("success=true");
    });
    // Check whether the bounded backward proof connected the exact placed endpoints.
    // Called by any_of() for the request's recorded connection events.
    require(routed == source_reachable,
            "the placed Fanout did not agree with the available route");
    require(!source_traced_forward && source_traced_backward == source_reachable,
            "the placed Fanout did not finish the source check before a deep forward search");
    if (source_reachable)
    {
        const auto &route = mesh.route(request);
        expectPath(route, alternate);
        require(route.front().type == Wire::WIRE_TILE_PIN && route.front().from == driver &&
                route.front().local == takeoff_local,
                "the placed Fanout did not use the output LOCAL that supplies its Takeoff");
    }
    expectPath(mesh.route(trunk_task), trunk);
    mesh.audit();
}
// Distinguish an isolated placed sink from a reachable Takeoff through either mapped output LOCAL.
// Called by case744() for the disconnected and source-only paths.

} // namespace

void case744()
{
    checkPlacedFanoutSource(false);
    checkPlacedFanoutSource(true);
    checkPlacedFanoutSource(true, secondary_local);
}
// Verify that placed Fanout reconnection proves the available Takeoff or free disconnection before a deep trace.
// Called by runRoutingEngineRegression() for 7.44_moving_checks_placed_fanout_source.

} // namespace routing_engines
