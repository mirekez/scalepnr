#include "Mesh.h"

namespace routing_engines
{

void case769()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(36, 16);
    constexpr Coord source{4, 4}, sibling_at{20, 5}, sink{27, 11};
    constexpr int lane_a = 180, lane_b = 181;
    auto request = connection(mesh, source, sink);
    request.fanout = true;
    auto &sibling = mesh.cell(sibling_at, "sibling", {{"I0", false}});
    mesh.net(*request.from, "O", sibling, "I0", "request");
    const auto trunk_task = mesh.task(*request.net, *request.from, sibling);
    const auto trunk = mesh.line({source, sibling_at});
    const auto expected = mesh.line({source, {9, 8}, {15, 8}, {21, 8}, {25, 9}, sink});

    constexpr Coord entrance{21, 5}, lower_entrance{21, 4}, last{32, 5};
    for (int lane = 0; lane < 15; ++lane)
    {
        const int entry = 80 + lane;
        mesh.jump(sibling_at, entrance, landing_node, entry, lane);
        mesh.jump(sibling_at, lower_entrance, landing_node, entry, lane);
        mesh.jump(entrance, {entrance.x + 1, entrance.y}, entry, lane_a);
        mesh.jump(entrance, {entrance.x + 1, entrance.y}, entry, lane_b, 1);
        mesh.jump(lower_entrance, {entrance.x + 1, entrance.y}, entry, lane_a);
        mesh.jump(lower_entrance, {entrance.x + 1, entrance.y}, entry, lane_b, 1);
    }
    for (int x = entrance.x + 1; x < last.x; ++x)
        for (const int entry : {lane_a, lane_b})
        {
            mesh.jump({x, entrance.y}, {x + 1, entrance.y}, entry, lane_a);
            mesh.jump({x, entrance.y}, {x + 1, entrance.y}, entry, lane_b, 1);
        }
    mesh.arc(last, CB_NODE_DST, lane_a, CB_NODE_LOCAL, 190);
    mesh.arc(last, CB_NODE_DST, lane_b, CB_NODE_LOCAL, 191);

    for (int lane = 0; lane < 4; ++lane)
    {
        const Coord unrelated{sink.x + lane, sink.y - 2};
        const auto incoming = mesh.jump(unrelated, sink, 187, 95 + lane, 6, true);
        mesh.arc(sink, CB_NODE_DST, incoming.dst, CB_NODE_LOCAL, input_local);
        for (int joint = 240; joint < 800; ++joint)
            mesh.arc(unrelated, CB_NODE_JOINT, joint, CB_NODE_SRC, incoming.jump);
    }
    mesh.finalize();
    mesh.store(trunk_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    require(traceMovingConnection(router, request, true, MovingForwardProbe::before_endpoint_relocation),
            "the retained tree left the driver's remaining free Takeoff unsearched");
    require(request.from->coord == source && request.to->coord == sink && !router.route_stage_failed,
            "the placed Fanout changed placement or failed the stage");
    expectPath(mesh.route(trunk_task), trunk);
    expectPath(mesh.route(request), expected);
    mesh.audit();
}
// Preserve Forward work for the driver's free Takeoff after routing attempts from the retained tree.
// Called by runRoutingEngineRegression() for 7.69_moving_preserves_forward_work_for_driver_takeoff.

} // namespace routing_engines
