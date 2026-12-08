#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

static void checkRemotePlacedProbe(bool from_retained, bool expect_disconnection)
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

    const Coord start = from_retained ? sibling : source;
    const int start_node = from_retained ? landing_node : output_local;
    const Coord entrance{5, start.y}, corridor_end{18, start.y};
    for (int lane = 0; lane < 9; ++lane)
    {
        const int arrival = first_lane + lane;
        mesh.jump(start, entrance, start_node, arrival, lane, !from_retained);
        mesh.jump(entrance, {6, start.y}, arrival, track_a);
        mesh.jump(entrance, {6, start.y}, arrival, track_b, 1);
    }
    for (int x = 6; x < corridor_end.x; ++x)
        for (int arrival : {track_a, track_b})
        {
            mesh.jump({x, start.y}, {x + 1, start.y}, arrival, track_a);
            mesh.jump({x, start.y}, {x + 1, start.y}, arrival, track_b, 1);
        }
    mesh.arc(corridor_end, CB_NODE_DST, track_a, CB_NODE_LOCAL, 181);
    mesh.arc(corridor_end, CB_NODE_DST, track_b, CB_NODE_LOCAL, 182);
    if (!expect_disconnection)
        for (int relay = 0; relay < 4; ++relay)
        {
            // Keep the backward connectivity check inconclusive when testing Forward work.
            const Coord remote{24 + relay % 2, 6 + relay / 2};
            const auto incoming = mesh.jump(remote, old_sink, 187, 94 + relay, 6, true);
            mesh.arc(old_sink, CB_NODE_DST, incoming.dst, CB_NODE_LOCAL, input_local);
            for (int joint = 240; joint < 800; ++joint)
                mesh.arc(remote, CB_NODE_JOINT, joint, CB_NODE_SRC, incoming.jump);
        }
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
    const auto phase = expect_disconnection
        ? "CONNECTION_SKIP phase=source_exit reason=disconnected_grounding"
        : from_retained ? "CONNECTION_END phase=retained_tree" : "CONNECTION_END phase=source_exit";
    require(std::ranges::any_of(router.failure_decisions, [&](const auto &decision)
    {
        return decision.contains(phase);
    }), "the placed probe used the wrong search phase for its Grounding result");
    // Check the retained search or the conclusive free-source skip before measuring work.
    // Called by any_of() for each recorded routing decision.
    require(work(Engine::moving_destination) - before <= initial_moving_placement_states + 40,
            "the remote placed probe consumed the work needed to try relocation");

    std::string reason;
    require(active.finish(router.routeWithSinkMoving(request, nullptr, &reason, false)), reason);
    require(request.from->coord == source && request.to->coord == new_sink &&
            router.routeTaskIsComplete(request), "the Fanout did not reconnect at a packable sink");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(trunk_task), trunk);
    mesh.audit();
}
// Bound a remote driver or retained probe and complete the Fanout through sink relocation.
// Called by case751() for a proved disconnection and both deeper placed probe phases.

void case751()
{
    checkRemotePlacedProbe(false, true);
    checkRemotePlacedProbe(false, false);
    checkRemotePlacedProbe(true, false);
}
// Verify that both kinds of remote placed probe leave work for relocation.
// Called by runRoutingEngineRegression() for 7.51_moving_remote_fanout_leaves_work_for_relocation.

} // namespace routing_engines
