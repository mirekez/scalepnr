#include "Mesh.h"

namespace routing_engines
{

static void checkHeldFanoutGrounding(bool hold_driver, bool nested_in_fanouts)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(28, 16);
    constexpr Coord source{2, 9}, sibling{8, 2}, departure{22, 6}, sink{23, 6};
    constexpr Coord owner_source{22, 11}, rejoin{24, 6}, owner_sink{26, 6};
    constexpr Coord partial_tip{8, 3};
    constexpr int alternate_output = 11, partial_output = 12;
    constexpr int owner_arrival = 91, sink_arrival = 92, rejoin_arrival = 93;
    auto request = connection(mesh, source, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "moved_output_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto stable = mesh.task(*request.net, *request.from, other);
    const auto sibling_path = mesh.line({source, {3, 4}, sibling});
    auto &driver = mesh.tile(source);
    auto &mapped_outputs = driver.tile_type->pin_map.output_nodes[
        driver.getNodeNum("LUT6", "O", request.from->pos)];
    mapped_outputs.setBit(alternate_output);
    driver.cb_type->local_output_nodes.setBit(alternate_output);
    Route partial;
    if (!hold_driver)
    {
        mapped_outputs.setBit(partial_output);
        driver.cb_type->local_output_nodes.setBit(partial_output);
        partial = {mesh.pin(source, partial_output, true),
            mesh.jump(source, {5, 4}, partial_output, landing_node, 0, true),
            mesh.jump({5, 4}, partial_tip, landing_node)};
    }

    const auto incumbent = connection(mesh, owner_source, owner_sink);
    const auto first = mesh.jump(owner_source, departure, output_local, owner_arrival, 0, true);
    const auto paired = mesh.jump(departure, sink, owner_arrival, sink_arrival);
    const auto original_return = mesh.jump(sink, rejoin, sink_arrival, rejoin_arrival);
    const auto tail = mesh.jump(rejoin, owner_sink, rejoin_arrival);
    Route original{mesh.pin(owner_source, output_local, true), first, paired, original_return, tail};
    mesh.ground(original, owner_sink, landing_node);
    Route bypass{original[0], first,
        mesh.jump(departure, {22, 7}, owner_arrival),
        mesh.jump({22, 7}, {23, 7}, landing_node),
        mesh.jump({23, 7}, rejoin, landing_node, rejoin_arrival), tail};
    mesh.ground(bypass, owner_sink, landing_node);

    Route expected{mesh.pin(source, alternate_output, true),
        mesh.jump(source, {7, 8}, alternate_output, landing_node, 0, true),
        mesh.jump({7, 8}, {12, 7}, landing_node),
        mesh.jump({12, 7}, {17, 6}, landing_node),
        mesh.jump({17, 6}, departure, landing_node)};
    mesh.arc(departure, CB_NODE_DST, landing_node, CB_NODE_SRC, paired.jump);
    auto last = paired;
    last.local = landing_node;
    expected.push_back(last);
    mesh.ground(expected, sink, sink_arrival);
    mesh.finalize();
    mesh.store(stable, sibling_path);
    mesh.store(incumbent, original);
    if (!hold_driver)
    {
        mesh.store(request, partial);
        mesh.tile(partial_tip).cb.dst_busy.nodes.setBit(landing_node);
    }

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    router.fanout_stage = nested_in_fanouts;
    router.route_progress_stage = nested_in_fanouts ? FANOUT_STAGE_INDEX : MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(hold_driver ? request.from : request.to);
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const bool connected = traceMovingConnection(router, request, true, MovingForwardProbe::before_endpoint_relocation);
    require(connected && active.finish(connected), hold_driver
        ? "the moved output missed a paired Grounding at its placed driver"
        : "the held input missed a paired Grounding while its branch was incomplete");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_occupied_grounding") && event.contains("success=true");
    }), "the bounded placed-driver Grounding probe did not complete the Fanout");
    require(request.from->coord == source && request.to->coord == sink,
            "the paired Grounding changed a placed endpoint");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(stable), sibling_path);
    expectPath(mesh.route(incumbent), bypass);
    require(router.route_stats.preempt_success == 1, "the paired Grounding did not commit one transit replacement");
    mesh.audit();
}
// Complete a held Fanout from its free mapped output and retain the paired Grounding owner's downstream route.
// Called by case880() with the driver or the input held during the two outer routing stages.

void case880()
{
    checkHeldFanoutGrounding(true, false);
    checkHeldFanoutGrounding(false, false);
    checkHeldFanoutGrounding(true, true);
    checkHeldFanoutGrounding(false, true);
}
// Check a placed Takeoff when either Fanout endpoint is held by Moving Trunks.
// Called by runRoutingEngineRegression() for 8.80_moving_reconnects_held_fanout_through_paired_grounding.

} // namespace routing_engines
