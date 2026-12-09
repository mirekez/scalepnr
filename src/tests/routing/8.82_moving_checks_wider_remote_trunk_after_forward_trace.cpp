#include "Mesh.h"

#include <algorithm>
#include <array>

namespace routing_engines
{

static void checkWiderGroundingAfterForward()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(18, 44);
    constexpr Coord driver{10, 3}, sink{10, 40};
    constexpr std::array detour{Coord{4, 5}, Coord{4, 9}, Coord{4, 13}, Coord{4, 17}, Coord{4, 21},
                                Coord{10, 24}, Coord{10, 28}, Coord{10, 32}, Coord{10, 36}, sink};
    auto request = connection(mesh, driver, sink);
    Route expected{mesh.pin(driver, output_local, true),
        mesh.jump(driver, detour.front(), output_local, landing_node, 0, true)};
    for (size_t hop = 1; hop < detour.size(); ++hop)
        expected.push_back(mesh.jump(detour[hop - 1], detour[hop], landing_node));
    mesh.ground(expected, sink, landing_node);

    constexpr Coord decoy_end{10, 39};
    constexpr int first_lane_dst = 80, lanes = 12;
    const auto first_decoy = mesh.jump(decoy_end, sink, first_lane_dst, 12);
    const auto second_decoy = mesh.jump(decoy_end, sink, first_lane_dst, 13, 1);
    for (int lane = 1; lane < lanes; ++lane)
    {
        mesh.arc(decoy_end, CB_NODE_DST, first_lane_dst + lane, CB_NODE_SRC, first_decoy.jump);
        mesh.arc(decoy_end, CB_NODE_DST, first_lane_dst + lane, CB_NODE_SRC, second_decoy.jump);
    }
    for (int y = 25; y < decoy_end.y; ++y)
        for (int lane = 0; lane < lanes; ++lane)
        {
            const Coord from{decoy_end.x, y};
            const auto edge = mesh.jump(from, {from.x, y + 1}, first_lane_dst, first_lane_dst + lane, lane);
            for (int input = 1; input < lanes; ++input)
                mesh.arc(from, CB_NODE_DST, first_lane_dst + input, CB_NODE_SRC, edge.jump);
        }
    Route decoy;
    mesh.ground(decoy, sink, first_decoy.dst);
    mesh.ground(decoy, sink, second_decoy.dst);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const bool complete = traceMovingConnection(router, request);
    require(complete && active.finish(complete), "the placed trunk missed the free wider corridor");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_remote_wider_arrivals") && event.contains("success=true");
    }), "the remote trunk skipped the bounded first-arrival proof");
    require(request.from->coord == driver && request.to->coord == sink &&
            router.route_stats.preempt_success == 0,
            "the placed trunk moved an endpoint or displaced another route");
    expectPath(mesh.route(request), expected);
    mesh.audit();
}
// Complete a remote placed trunk beyond shallow JUMP limits while sharing work across ingress alternatives.
// Called by case882() with disconnected Grounding arrivals inside the corridor.

static void checkPlacedTakeoffCorridor()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(18, 44);
    constexpr Coord driver{10, 2}, sink{10, 40};
    constexpr Coord approach{10, 39}, bridge{4, 37}, outside{2, 36};
    constexpr int first_lane = 90, lanes = 12;
    auto request = connection(mesh, driver, sink);
    const auto expected = mesh.line({driver, {4, 5}, {4, 8}, {4, 11}, {4, 14}, {4, 17},
                                    {4, 20}, {4, 23}, {4, 26}, {4, 29}, {4, 32}, {4, 35}, sink});

    const auto join = mesh.jump(bridge, approach, first_lane, first_lane);
    for (int ingress = 0; ingress < 4; ++ingress)
    {
        Route wrong{mesh.jump(approach, sink, join.dst, 12 + ingress, ingress)};
        mesh.ground(wrong, sink, wrong.front().dst);
    }

    for (int lane = 0; lane < lanes; ++lane)
    {
        const auto edge = mesh.jump(outside, bridge, first_lane, first_lane + lane, lane);
        mesh.arc(bridge, CB_NODE_DST, edge.dst, CB_NODE_SRC, join.jump);
        for (int predecessor = 1; predecessor < lanes; ++predecessor)
            mesh.arc(outside, CB_NODE_DST, first_lane + predecessor, CB_NODE_SRC, edge.jump);
        for (int y = 18; y < outside.y; ++y)
        {
            const Coord from{outside.x, y};
            const auto edge = mesh.jump(from, {from.x, y + 1}, first_lane, first_lane + lane, lane);
            for (int predecessor = 1; predecessor < lanes; ++predecessor)
                mesh.arc(from, CB_NODE_DST, first_lane + predecessor, CB_NODE_SRC, edge.jump);
        }

    }

    mesh.finalize();
    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const bool complete = traceMovingConnection(router, request);
    require(complete && active.finish(complete), "the placed trace spent its work outside the driver's corridor");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_remote_wider_arrivals") && event.contains("success=true");
    }), "the bounded first-arrival proof did not complete the route");
    expectPath(mesh.route(request), expected);
    mesh.audit();
}
// Bound remote first-arrival search by the placed driver when shifted arrivals admit an unusable corridor.
// Called by case882() with four Grounding entries into the same corridor outside the placed bounds.

void case882()
{
    checkWiderGroundingAfterForward();
    checkPlacedTakeoffCorridor();
}
// Check that a remote placed trunk can get past dead arrivals without moving either endpoint.
// Called by runRoutingEngineRegression() for 8.82_moving_checks_wider_remote_trunk_after_forward_trace.

} // namespace routing_engines
