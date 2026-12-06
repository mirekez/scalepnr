#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{
namespace
{

void checkPlacedFanoutSource(bool source_reachable)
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
    Route alternate{trunk.front(), mesh.jump(driver, takeoff, output_local, landing_node, 2, true),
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
    const bool source_traced = std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_BEGIN phase=source_exit");
    });
    // Record whether Moving searched from the fixed driver after testing Grounding.
    // Called by any_of() for the request's recorded connection events.
    require(routed == source_reachable && source_traced == source_reachable,
            "the placed Fanout source was traced without a path or skipped with one");
    if (source_reachable)
        expectPath(mesh.route(request), alternate);
    expectPath(mesh.route(trunk_task), trunk);
    mesh.audit();
}
// Distinguish an isolated placed sink from a reachable second driver Takeoff.
// Called by case744() for the disconnected and source-only paths.

} // namespace

void case744()
{
    checkPlacedFanoutSource(false);
    checkPlacedFanoutSource(true);
}
// Verify that placed Fanout reconnection reports a disconnected source before a deep trace.
// Called by runRoutingEngineRegression() for 7.44_moving_checks_placed_fanout_source.

} // namespace routing_engines
