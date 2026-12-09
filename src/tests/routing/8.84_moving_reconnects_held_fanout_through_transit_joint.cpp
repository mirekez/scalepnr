#include "Mesh.h"

namespace routing_engines
{

static void checkHeldFanoutTransitJoint(bool has_detour)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(28, 16);
    constexpr Coord source{2, 9}, sibling{8, 2}, departure{22, 6}, sink{23, 6};
    constexpr Coord owner_source{22, 11}, rejoin{24, 6}, owner_sink{26, 6};
    constexpr int other_output = 11, partial_output = 12, joint = 61;
    constexpr int owner_arrival = 91, sink_arrival = 92, rejoin_arrival = 93, requester_arrival = 94;
    auto request = connection(mesh, source, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "existing_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto stable = mesh.task(*request.net, *request.from, other);
    const auto sibling_path = mesh.line({source, {3, 4}, sibling});
    auto &driver = mesh.tile(source);
    auto &outputs = driver.tile_type->pin_map.output_nodes[
        driver.getNodeNum("LUT6", "O", request.from->pos)];
    outputs.setBit(other_output);
    outputs.setBit(partial_output);
    driver.cb_type->local_output_nodes.setBit(other_output);
    driver.cb_type->local_output_nodes.setBit(partial_output);
    const Route partial{mesh.pin(source, partial_output, true),
        mesh.jump(source, {5, 4}, partial_output, landing_node, 0, true),
        mesh.jump({5, 4}, {8, 3}, landing_node)};

    const auto owner = connection(mesh, owner_source, owner_sink);
    const auto owner_takeoff = mesh.jump(owner_source, departure, output_local, owner_arrival, 0, true);
    const auto owner_ingress = mesh.jump(departure, sink, owner_arrival, sink_arrival);
    const auto contested = mesh.jump(sink, rejoin, sink_arrival, rejoin_arrival, 0, false, joint);
    const auto tail = mesh.jump(rejoin, owner_sink, rejoin_arrival);
    Route original{mesh.pin(owner_source, output_local, true), owner_takeoff, owner_ingress, contested, tail};
    mesh.ground(original, owner_sink, landing_node);
    Route detour{original[0], owner_takeoff, owner_ingress};
    if (has_detour)
    {
        detour.push_back(mesh.jump(sink, {23, 7}, sink_arrival));
        detour.push_back(mesh.jump({23, 7}, rejoin, landing_node, rejoin_arrival));
        detour.push_back(tail);
        mesh.ground(detour, owner_sink, landing_node);
    }

    Route expected{mesh.pin(source, other_output, true),
        mesh.jump(source, {7, 8}, other_output, landing_node, 0, true),
        mesh.jump({7, 8}, {12, 7}, landing_node),
        mesh.jump({12, 7}, {17, 6}, landing_node),
        mesh.jump({17, 6}, departure, landing_node),
        mesh.jump(departure, sink, landing_node, requester_arrival, 1)};
    mesh.ground(expected, sink, requester_arrival, input_local, joint);
    mesh.finalize();
    mesh.store(stable, sibling_path);
    mesh.store(request, partial);
    mesh.tile({8, 3}).cb.dst_busy.nodes.setBit(landing_node);
    mesh.store(owner, original);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    pnr::RouteDesign::ActiveRouteRequest enclosing_move(router, stable, false);
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const bool complete = traceMovingConnection(router, request, true, MovingForwardProbe::before_endpoint_relocation);
    require(complete == has_detour, has_detour ? "the held Fanout missed its occupied Grounding JOINT"
                                             : "the held Fanout took a JOINT without a replacement");
    require(active.finish(complete) == complete, "the held Fanout left an incomplete replacement");
    require(request.from->coord == source && request.to->coord == sink, "a held endpoint was moved");
    require(router.route_stats.preempt_success == (has_detour ? 1 : 0), "the proof cut an unexpected route");
    expectPath(mesh.route(stable), sibling_path);
    expectPath(mesh.route(owner), has_detour ? detour : original);
    require(router.routeTaskIsComplete(request) == has_detour, "the requester has the wrong completion state");
    if (has_detour)
        expectPath(mesh.route(request), expected);
    mesh.audit();
}
// Prove a held Fanout through a single Grounding JOINT while preserving the incumbent's tail.
// Called by case884() with connected and disconnected incumbent detours.

void case884()
{
    checkHeldFanoutTransitJoint(true);
    checkHeldFanoutTransitJoint(false);
}
// Confirm Moving Destinations tries the placed driver for an occupied transit JOINT.
// Called by runRoutingEngineRegression() for 8.84_moving_reconnects_held_fanout_through_transit_joint.

} // namespace routing_engines
