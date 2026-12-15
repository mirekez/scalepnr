#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

static void reconnectHeldRemoteFanout(bool dense_ingress)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(24, 76);
    constexpr Coord driver{12, 73}, sibling{13, 73}, sink{12, 4};
    constexpr int alternate_output = 11;
    auto request = connection(mesh, driver, sink);
    auto &other = mesh.cell(sibling, "routed_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto trunk = mesh.task(*request.net, *request.from, other);
    const auto trunk_path = mesh.line({driver, sibling});
    auto &source = mesh.tile(driver);
    source.tile_type->pin_map.output_nodes[source.getNodeNum("LUT6", "O", request.from->pos)]
        .setBit(alternate_output);
    source.cb_type->local_output_nodes.setBit(alternate_output);
    request.fanout = true;
    const auto expected = mesh.line({driver, {12, 69}, {12, 65}, {12, 61}, {12, 57}, {12, 53},
        {12, 49}, {12, 45}, {12, 41}, {5, 40}, {5, 36}, {5, 32}, {5, 28}, {5, 24},
        {5, 20}, {11, 16}, {12, 12}, {12, 8}, sink}, alternate_output);

    // The dense variant also consumes the wider backward allowance before it sees the free path.
    constexpr int disconnected_arrival = 23;
    const int joint_limit = dense_ingress ? 3900 : 600;
    Coord downstream = sink;
    for (int y = 10; y <= 64; y += 6)
    {
        const Coord upstream{12, y};
        const auto jump = mesh.jump(upstream, downstream, disconnected_arrival, disconnected_arrival, 1);
        for (int joint = 100; joint < joint_limit; ++joint)
            mesh.arc(upstream, CB_NODE_JOINT, joint, CB_NODE_SRC, jump.jump);
        downstream = upstream;
    }
    mesh.arc(sink, CB_NODE_DST, disconnected_arrival, CB_NODE_LOCAL, input_local);
    mesh.finalize();
    mesh.store(trunk, trunk_path);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    require(router.reconnectPlacedConnection(request, MovingForwardProbe::before_endpoint_relocation),
            dense_ingress ? "dense reverse ingress hid the held Fanout's wider path"
                          : "the held Fanout missed the free wider path from its placed driver");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_wider_held_fanout") && event.contains("success=true");
    }), "the held Fanout did not use the wider driver fallback");
    if (dense_ingress)
        require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
        {
            return event.contains("phase=source_wider_held_fanout_forward") && event.contains("success=true");
        }), "the dense held Fanout did not complete from its alternate driver LOCAL");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(trunk), trunk_path);
    require(request.from->coord == driver && request.to->coord == sink &&
            router.route_stats.preempt_success == 0,
            "the wider held Fanout changed a placement or displaced an incumbent");
    mesh.audit();
}
// Reconnect a held Fanout from a free alternate LOCAL while preserving its routed sibling.
// Called by case7106() with each predecessor density.

void case7106()
{
    reconnectHeldRemoteFanout(false);
    reconnectHeldRemoteFanout(true);
}
// Exercise ordinary and dense reverse ingress on the same wider held Fanout.
// Called by runRoutingEngineRegression() for 7.106_moving_reconnects_held_remote_fanout_from_driver.

} // namespace routing_engines
