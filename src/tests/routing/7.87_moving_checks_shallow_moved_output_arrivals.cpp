#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case787()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(24, 28);
    constexpr Coord driver{12, 17}, sink{12, 12}, sibling_at{12, 18};
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &sibling = mesh.cell(sibling_at, "existing_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", sibling, "I0", "request");
    const auto retained = mesh.task(*request.net, *request.from, sibling);
    const auto trunk = mesh.line({driver, sibling_at});
    const auto expected = mesh.line({driver, {6, 16}, {5, 15}, {5, 14}, {6, 13},
                                    {8, 13}, {9, 14}, {11, 14}, sink});

    constexpr int first_lane = 80, lane_count = 4;
    constexpr Coord dead_end_departure{13, 12};
    const auto early_ingress = mesh.jump(dead_end_departure, sink, first_lane, 12);
    for (int lane = 1; lane < lane_count; ++lane)
        mesh.arc(dead_end_departure, CB_NODE_DST, first_lane + lane, CB_NODE_SRC, early_ingress.jump);
    for (int y = 13; y < 20; ++y)
        for (int lane = 0; lane < lane_count; ++lane)
        {
            const Coord from{dead_end_departure.x, y};
            const auto edge = mesh.jump(from, {from.x, y - 1}, first_lane, first_lane + lane, lane);
            for (int input = 1; input < lane_count; ++input)
                mesh.arc(from, CB_NODE_DST, first_lane + input, CB_NODE_SRC, edge.jump);
        }
    Route disconnected;
    mesh.ground(disconnected, sink, early_ingress.dst);
    mesh.finalize();
    mesh.store(retained, trunk);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(request.from);
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const auto wider_before = work(Engine::moving_trunk);
    const bool connected = traceMovingConnection(router, request, true,
                                                  MovingForwardProbe::before_endpoint_relocation);
    require(active.finish(connected), "the moved output could not reach its placed sink");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_nearby_wider_arrivals") && event.contains("success=true");
    }), "the moved output skipped the shallow free Takeoff search with preemption enabled");
    require(std::ranges::none_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_BEGIN phase=retained_tree");
    }), "the moved output traced the retained tree deeply before finding its free path");
    require(work(Engine::moving_trunk) - wider_before <= 3 * full_search_states_per_hop / 2,
            "the shallow wider Takeoff exceeded its Grounding allowance");
    require(request.from->coord == driver && request.to->coord == sink && router.route_stats.preempt_success == 0,
            "the wider Takeoff moved an endpoint or displaced an owner");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(retained), trunk);
    mesh.audit();
}
// Verify the shallow wider Takeoff after a driver move with preemption enabled.
// Called by runRoutingEngineRegression() for 7.87_moving_checks_shallow_moved_output_arrivals.

} // namespace routing_engines
