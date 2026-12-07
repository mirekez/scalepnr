#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case765()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(30, 16);
    constexpr Coord source{4, 4}, remote_sibling{4, 2}, nearby_sibling{22, 4};
    constexpr Coord old_sink{24, 5}, new_sink{4, 8};
    constexpr int first_lane = 80, track_a = 90, track_b = 91;
    auto request = connection(mesh, source, old_sink);
    request.fanout = true;
    request.from->outline.fixed = true;
    mesh.packable(new_sink);
    auto &other = mesh.cell(remote_sibling, "remote_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({source, remote_sibling});
    auto &close = mesh.cell(nearby_sibling, "nearby_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", close, "I0", "request");
    const auto close_task = mesh.task(*request.net, *request.from, close);
    const auto close_path = mesh.line({source, nearby_sibling});
    const auto expected = mesh.line({source, new_sink});
    mesh.jump({24, 4}, old_sink, output_local, landing_node, 5, true);
    mesh.arc(old_sink, CB_NODE_DST, landing_node, CB_NODE_LOCAL, input_local);

    constexpr Coord entrance{5, remote_sibling.y}, corridor_end{18, remote_sibling.y};
    for (int lane = 0; lane < 9; ++lane)
    {
        const int arrival = first_lane + lane;
        mesh.jump(remote_sibling, entrance, landing_node, arrival, lane);
        mesh.jump(entrance, {6, remote_sibling.y}, arrival, track_a);
        mesh.jump(entrance, {6, remote_sibling.y}, arrival, track_b, 1);
    }
    for (int x = 6; x < corridor_end.x; ++x)
        for (int arrival : {track_a, track_b})
        {
            mesh.jump({x, remote_sibling.y}, {x + 1, remote_sibling.y}, arrival, track_a);
            mesh.jump({x, remote_sibling.y}, {x + 1, remote_sibling.y}, arrival, track_b, 1);
        }
    mesh.arc(corridor_end, CB_NODE_DST, track_a, CB_NODE_LOCAL, 181);
    mesh.arc(corridor_end, CB_NODE_DST, track_b, CB_NODE_LOCAL, 182);
    for (int relay = 0; relay < 4; ++relay)
    {
        // Keep the backward connectivity check inconclusive within its state allowance.
        const Coord remote{24 + relay % 2, 6 + relay / 2};
        const auto incoming = mesh.jump(remote, old_sink, 187, 94 + relay, 6, true);
        mesh.arc(old_sink, CB_NODE_DST, incoming.dst, CB_NODE_LOCAL, input_local);
        for (int joint = 240; joint < 800; ++joint)
            mesh.arc(remote, CB_NODE_JOINT, joint, CB_NODE_SRC, incoming.jump);
    }
    mesh.finalize();
    mesh.store(trunk_task, trunk);
    mesh.store(close_task, close_path);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.route_preemption_enabled = true;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    const auto before = work(Engine::moving_destination);
    require(!traceMovingConnection(router, request, true, MovingForwardProbe::before_endpoint_relocation),
            "the placed Fanout unexpectedly reached the isolated sink");
    const auto expanded = work(Engine::moving_destination) - before;
    constexpr auto phase = "CONNECTION_END phase=retained_tree";
    require(std::ranges::any_of(router.failure_decisions, [&](const auto &decision)
    {
        return decision.contains(phase);
    }), "the placed probe skipped the expected forward phase");
    // Confirm that the placed probe reaches the expected deeper phase before checking its work.
    // Called by any_of() for each recorded routing decision.
    require(expanded > fixed_trace_budget && expanded <= initial_moving_placement_states + 40,
            "the remote retained probe tried " + std::to_string(expanded) +
                " states before sink relocation");

    std::string reason;
    require(active.finish(router.routeWithSinkMoving(request, nullptr, &reason, false)), reason);
    require(request.from->coord == source && request.to->coord == new_sink &&
            router.routeTaskIsComplete(request), "the Fanout did not reconnect at a packable sink");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(trunk_task), trunk);
    expectPath(mesh.route(close_task), close_path);
    mesh.audit();
}
// Bound a remote retained branch after a nearer one and connect the Fanout through sink relocation.
// Called by runRoutingEngineRegression() for 7.65_moving_bounds_late_remote_retained_branch.

} // namespace routing_engines
