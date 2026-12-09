#include "Mesh.h"

namespace routing_engines
{

void case883()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord driver{9, 2}, sink{8, 7}, departure{8, 6};
    constexpr Coord owner_driver{7, 5}, owner_return{8, 8}, owner_sink{9, 9};
    constexpr int request_dst = 70, owner_dst = 71, sink_dst = 72, return_dst = 73;
    auto request = connection(mesh, driver, sink);
    auto &owner_source = mesh.cell(owner_driver, "transit_driver", {{"O", true}});
    auto &owner_load = mesh.cell(owner_sink, "transit_load", {{"I0", false}});
    auto &owner_net = mesh.net(owner_source, "O", owner_load, "I0", "transit");
    const auto owner = mesh.task(owner_net, owner_source, owner_load);

    const auto contested = mesh.jump(departure, sink, owner_dst, sink_dst);
    const auto return_jump = mesh.jump(sink, owner_return, sink_dst, return_dst);
    const auto takeoff = mesh.jump(owner_driver, departure, output_local, owner_dst, 0, true);
    const auto tail = mesh.jump(owner_return, owner_sink, return_dst);
    const auto owner_pin = mesh.pin(owner_driver, output_local, true);
    Route original{owner_pin, takeoff, contested, return_jump, tail};
    mesh.ground(original, owner_sink, landing_node);
    Route bypass{owner_pin, takeoff, mesh.jump(departure, {7, 6}, owner_dst),
                 mesh.jump({7, 6}, owner_return, landing_node, return_dst), tail};
    mesh.ground(bypass, owner_sink, landing_node);

    Route expected{mesh.pin(driver, output_local, true),
                   mesh.jump(driver, {9, 4}, output_local, landing_node, 0, true),
                   mesh.jump({9, 4}, {2, 4}, landing_node),
                   mesh.jump({2, 4}, {8, 4}, landing_node),
                   mesh.jump({8, 4}, departure, landing_node, request_dst)};
    mesh.arc(departure, CB_NODE_DST, request_dst, CB_NODE_SRC, contested.jump);
    auto last = contested;
    last.local = request_dst;
    expected.push_back(last);
    mesh.ground(expected, sink, sink_dst);
    mesh.finalize();
    mesh.store(owner, original);
    mesh.audit();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    pnr::RouteDesign::MovingConnectionFailure enclosing_move;
    std::string reason;
    const bool connected = router.routeWithDriverMoving(
        request, nullptr, &reason, nullptr, nullptr, nullptr, &enclosing_move);
    require(connected, "the held input missed its paired Grounding within seven Tiles: " + reason);
    require(request.from->coord == driver && request.to->coord == sink,
            "the held input moved either placed endpoint");
    require(router.route_stats.preempt_success == 1,
            "the held input must replace exactly one transit binding");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(owner), bypass);
    mesh.audit();
}
// Reconnect a held input through an occupied Grounding whose free approach needs seven-Tile bounds.
// Called by runRoutingEngineRegression() for 8.83_moving_checks_wider_paired_grounding_for_held_input.

} // namespace routing_engines
