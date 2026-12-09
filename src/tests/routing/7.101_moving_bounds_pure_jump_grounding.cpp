#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case7101()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord driver{9, 1}, branch{9, 3}, sibling_at{9, 4}, sink{9, 8};
    constexpr Coord approach{9, 7}, outer{1, 8}, turn{8, 8};
    constexpr int free_dst = 70, occupied_dst = 71, approach_dst = 72;
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &sibling = mesh.cell(sibling_at, "stable_load", {{"I0", false}});
    mesh.net(*request.from, "O", sibling, "I0", "request");
    const auto retained = mesh.task(*request.net, *request.from, sibling);
    const auto trunk = mesh.line({driver, branch, sibling_at});

    const auto free_ingress = mesh.jump(turn, sink, landing_node, free_dst);
    const auto outer_jump = mesh.jump(outer, turn, landing_node);
    mesh.arc(sink, CB_NODE_DST, free_ingress.dst, CB_NODE_LOCAL, input_local);
    for (int joint = 240; joint < 2460; ++joint)
        mesh.arc(outer, CB_NODE_JOINT, joint, CB_NODE_SRC, outer_jump.jump);

    auto wanted = Route{trunk[0], trunk[1], mesh.jump(branch, approach, landing_node, approach_dst),
                        mesh.jump(approach, sink, approach_dst, occupied_dst)};
    mesh.ground(wanted, sink, occupied_dst);
    constexpr Coord owner_driver{7, 6}, owner_sink{8, 9};
    constexpr int owner_arrival = 73, owner_terminal = 74;
    auto &owner_source = mesh.cell(owner_driver, "transit_driver", {{"O", true}});
    auto &owner_load = mesh.cell(owner_sink, "transit_load", {{"I0", false}});
    auto &owner_net = mesh.net(owner_source, "O", owner_load, "I0", "transit");
    const auto owner = mesh.task(owner_net, owner_source, owner_load);
    const auto owner_pin = mesh.pin(owner_driver, output_local, true);
    const auto owner_takeoff = mesh.jump(owner_driver, approach, output_local, owner_arrival, 0, true);
    Route original{owner_pin, owner_takeoff,
                   mesh.jump(approach, sink, owner_arrival, occupied_dst, 1),
                   mesh.jump(sink, owner_sink, occupied_dst, owner_terminal)};
    mesh.ground(original, owner_sink, owner_terminal);
    Route bypass{owner_pin, owner_takeoff, mesh.jump(approach, owner_sink, owner_arrival, owner_terminal)};
    mesh.ground(bypass, owner_sink, owner_terminal);
    mesh.finalize();
    mesh.store(retained, trunk);
    mesh.store(owner, original);
    mesh.audit();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    const bool connected = traceMovingConnection(router, request, true,
                                                  MovingForwardProbe::before_endpoint_relocation);
    require(active.finish(connected), "the bounded check missed the available occupied Grounding");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_SKIP phase=retained_tree reason=disconnected_grounding");
    }), "the free Grounding searched past every retained start's seven-Tile bounds");
    require(std::ranges::none_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_BEGIN phase=retained_tree");
    }), "the router deepened a free search through an unreachable JUMP");
    expectPath(mesh.route(request), wanted);
    expectPath(mesh.route(retained), trunk);
    expectPath(mesh.route(owner), bypass);
    require(router.route_stats.preempt_success == 1, "the router did not replace the single Grounding owner");
    mesh.audit();
}
// Screen an isolated pure JUMP corridor before proving a different occupied Grounding.
// Called by runRoutingEngineRegression() for 7.101_moving_bounds_pure_jump_grounding.

} // namespace routing_engines
