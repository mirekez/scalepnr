#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case751()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(30, 16);
    constexpr Coord source{4, 4}, sibling{4, 2}, old_sink{24, 5}, new_sink{4, 8};
    constexpr int first_lane = 80, track_a = 90, track_b = 91;
    auto request = connection(mesh, source, old_sink);
    request.fanout = true;
    request.from->outline.fixed = true;
    mesh.packable(new_sink);
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({source, sibling});
    const auto expected = mesh.line({source, new_sink});
    mesh.jump({24, 4}, old_sink, output_local, landing_node, 5, true);
    mesh.arc(old_sink, CB_NODE_DST, landing_node, CB_NODE_LOCAL, input_local);

    constexpr Coord entrance{5, 4}, corridor_end{18, 4};
    for (int lane = 0; lane < 9; ++lane)
    {
        const int arrival = first_lane + lane;
        mesh.jump(source, entrance, output_local, arrival, lane, true);
        mesh.jump(entrance, {6, 4}, arrival, track_a);
        mesh.jump(entrance, {6, 4}, arrival, track_b, 1);
    }
    for (int x = 6; x < corridor_end.x; ++x)
        for (int arrival : {track_a, track_b})
        {
            mesh.jump({x, 4}, {x + 1, 4}, arrival, track_a);
            mesh.jump({x, 4}, {x + 1, 4}, arrival, track_b, 1);
        }
    mesh.arc(corridor_end, CB_NODE_DST, track_a, CB_NODE_LOCAL, 181);
    mesh.arc(corridor_end, CB_NODE_DST, track_b, CB_NODE_LOCAL, 182);
    mesh.finalize();
    mesh.store(trunk_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.route_preemption_enabled = true;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    const auto before = work(Engine::moving_destination);
    require(!traceMovingConnection(router, request, true, MovingForwardProbe::before_endpoint_relocation),
            "the placed Fanout unexpectedly reached the isolated sink");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &decision)
    {
        return decision.contains("CONNECTION_END phase=source_exit");
    }), "the placed probe skipped the driver's Takeoff");
    // Confirm that the placed probe reaches its deep Takeoff phase before checking its work.
    // Called by any_of() for each recorded routing decision.
    require(work(Engine::moving_destination) - before <= 2 * full_search_states_per_hop + 40,
            "the remote placed Takeoff consumed the work needed to try relocation");

    std::string reason;
    require(active.finish(router.routeWithSinkMoving(request, nullptr, &reason, false)), reason);
    require(request.from->coord == source && request.to->coord == new_sink &&
            router.routeTaskIsComplete(request), "the Fanout did not reconnect at a packable sink");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(trunk_task), trunk);
    mesh.audit();
}
// Bound the remote placed Fanout Takeoff and complete the request through sink relocation.
// Called by runRoutingEngineRegression() for 7.51_moving_remote_fanout_leaves_work_for_relocation.
// Each iteration adds physical JUMPs to a lane or Tile, which a connectivity mask alone cannot create.

} // namespace routing_engines
