#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case780()
{
    using namespace pnr::route_detail;
    Mesh mesh(10, 16);
    constexpr Coord driver{9, 15}, remote_branch{8, 14}, sink{7, 0}, sibling{9, 1};
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "routed_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto retained = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, remote_branch, {9, 8}, {9, 4}, sibling});
    const auto expected = mesh.line({driver, remote_branch, {1, 14}, {0, 8}, {0, 2}, sink});
    mesh.finalize();
    mesh.store(retained, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    const bool complete = traceMovingConnection(router, request, true,
                                                MovingForwardProbe::before_endpoint_relocation);
    require(active.finish(complete), "the placed Fanout missed its free wider Grounding");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=nearby_retained_grounding ") &&
               event.contains("wider_retry=true ") && event.contains("success=false");
    }), "the nearby retained search did not encounter the wider approach");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=remote_retained_grounding ") &&
               event.contains("wider_retry=true ") && event.contains("success=true");
    }), "the placed probe missed the free wider route from the remote retained branch");
    require(std::ranges::none_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_BEGIN phase=retained_tree ");
    }), "the placed probe traced the retained tree before trying wider remote Grounding");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(retained), trunk);
    require(request.from->coord == driver && request.to->coord == sink,
            "the placed probe changed a Fanout endpoint");
    mesh.audit();
}
// Prioritize the wider Grounding approach to a remote retained DST in a placed Fanout.
// Called by runRoutingEngineRegression() for 7.80_moving_checks_wider_remote_retained_grounding.

} // namespace routing_engines
