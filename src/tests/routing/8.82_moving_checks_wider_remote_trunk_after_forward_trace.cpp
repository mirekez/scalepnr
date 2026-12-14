#include "Mesh.h"

#include <algorithm>
#include <array>
#include <optional>

namespace routing_engines
{

static void checkWiderRemoteTrunk(bool displaced_output)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(18, 44);
    constexpr Coord driver{10, 3}, sink{10, 40};
    constexpr Coord parent_tile{11, 3};
    constexpr std::array detour{Coord{4, 5}, Coord{4, 9}, Coord{4, 13}, Coord{4, 17}, Coord{4, 21},
                                Coord{10, 24}, Coord{10, 28}, Coord{10, 32}, Coord{10, 36}, sink};
    auto &source = mesh.cell(driver, "driver", {{"I0", false}, {"O", true}});
    auto &load = mesh.cell(sink, "sink", {{"I0", false}});
    auto &parent_driver = mesh.cell(parent_tile, "parent", {{"O", true}});
    auto &signal = mesh.net(source, "O", load, "I0", "request");
    auto &trigger = mesh.net(parent_driver, "O", source, "I0", "enclosing_move");
    auto request = mesh.task(signal, source, load);
    const auto parent = mesh.task(trigger, parent_driver, source);
    const auto parent_route = mesh.line({parent_tile, driver});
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
    mesh.store(parent, parent_route);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.moving_trunks_stage = !displaced_output;
    router.route_progress_stage = displaced_output ? MOVING_DESTINATIONS_STAGE_INDEX : MOVING_TRUNKS_STAGE_INDEX;
    std::optional<pnr::RouteDesign::ActiveRouteRequest> enclosing_move;
    if (displaced_output)
    {
        router.moving_input_cells.insert(&source);
        enclosing_move.emplace(router, parent, true);
    }
    {
        pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
        const auto probe = displaced_output ? MovingForwardProbe::displaced_output_trunk : MovingForwardProbe::normal;
        const bool complete = traceMovingConnection(router, request, true, probe);
        require(complete && active.finish(complete), displaced_output
            ? "the displaced output missed the free wider corridor"
            : "the placed trunk missed the free wider corridor");
    }
    if (enclosing_move)
        require(enclosing_move->finish(true), "the enclosing move lost its completed input");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_remote_wider_arrivals") && event.contains("success=true");
    }), "the remote trunk skipped the bounded first-arrival proof");
    require(request.from->coord == driver && request.to->coord == sink &&
            router.route_stats.preempt_success == 0,
            "the placed trunk moved an endpoint or displaced another route");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(parent), parent_route);
    mesh.audit();
}
// Complete a remote trunk beyond shallow JUMP limits at the top level and for a displaced output.
// Called by case882() for Moving Trunks and Moving Destinations.

void case882()
{
    checkWiderRemoteTrunk(false);
    checkWiderRemoteTrunk(true);
}
// Verify the wider placed proof in both Moving stages.
// Called by runRoutingEngineRegression() for 8.82_moving_checks_wider_remote_trunk_after_forward_trace.

} // namespace routing_engines
