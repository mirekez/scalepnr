#include "Mesh.h"

namespace routing_engines
{

void case53()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(28, 16);
    constexpr Coord source{13, 4}, turn{12, 5}, crossing{12, 6}, sink{13, 6};
    constexpr Coord incumbent_source{9, 6}, incumbent_sink{19, 6}, relay{23, 11};
    constexpr int occupied_dst = 71, retained_dst = 70, bypass_dst = 85, relay_local = 141;
    auto requester = connection(mesh, source, sink);
    requester.from->outline.fixed = requester.to->outline.fixed = true;
    const auto incumbent = connection(mesh, incumbent_source, incumbent_sink);
    const auto exit = mesh.jump(incumbent_source, crossing, output_local, retained_dst, 0, true);

    Wire takeoff;
    takeoff.type = Wire::WIRE_ROUTE_EDGE;
    takeoff.from = takeoff.to = incumbent_source;
    takeoff.from_node_type = CB_NODE_LOCAL;
    takeoff.from_node = output_local;
    takeoff.to_node_type = CB_NODE_SRC;
    takeoff.to_node = exit.jump;
    takeoff.owns_from = true;
    Wire first_jump;
    first_jump.type = Wire::WIRE_ROUTE_EDGE;
    first_jump.from = incumbent_source;
    first_jump.to = crossing;
    first_jump.from_node_type = CB_NODE_SRC;
    first_jump.from_node = exit.jump;
    first_jump.to_node_type = CB_NODE_DST;
    first_jump.to_node = retained_dst;

    Route original{mesh.pin(incumbent_source, output_local, true), takeoff, first_jump,
                   mesh.jump(crossing, sink, retained_dst, occupied_dst),
                   mesh.jump(sink, incumbent_sink, occupied_dst, 73)};
    mesh.ground(original, incumbent_sink, 73);
    Route replacement(original.begin(), original.begin() + 3);
    for (const Coord next : {Coord{18, 6}, {21, 10}, {19, 11}, {22, 11}, relay, {19, 7}, incumbent_sink})
    {
        const Coord previous = replacement.back().to;
        const int arrival = previous == crossing ? retained_dst : bypass_dst;
        const auto jump = mesh.jump(previous, next, arrival, bypass_dst);
        if (previous == relay)
        {
            mesh.tile(relay).cb_type->dst_src[bypass_dst].nodes.clearBit(jump.jump);
            mesh.arc(relay, CB_NODE_DST, bypass_dst, CB_NODE_LOCAL, relay_local);
            mesh.arc(relay, CB_NODE_LOCAL, relay_local, CB_NODE_SRC, jump.jump);
        }
        replacement.push_back(jump);
    }
    mesh.ground(replacement, incumbent_sink, bypass_dst);

    Route expected{mesh.pin(source, output_local, true),
                   mesh.jump(source, turn, output_local, 86, 0, true),
                   mesh.jump(turn, crossing, 86, 87, 0, false, 55),
                   mesh.jump(crossing, sink, 87, occupied_dst)};
    mesh.ground(expected, sink, occupied_dst);
    mesh.finalize();
    const size_t owner = mesh.store(incumbent, original);
    require(!canPreemptNetRouteFromNodes(*incumbent.net, owner, {{incumbent_source, CB_NODE_SRC, exit.jump}}),
            "preemption released the incumbent's first physical Takeoff");

    auto &router = mesh.router;
    router.route_preemption_enabled = router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    std::string reason;
    const bool completed = router.routeWithDriverMoving(requester, nullptr, &reason,
        nullptr, nullptr, nullptr, nullptr, true);
    require(completed, reason);
    expectPath(mesh.route(incumbent), replacement);
    expectPath(mesh.route(requester), expected);
    mesh.audit();
}
// Preserve the typed first JUMP while replacing the incumbent's later occupied SRC and DST.
// Called by runRoutingEngineRegression() for 5.3_preemption_preserves_typed_first_jump.

} // namespace routing_engines
