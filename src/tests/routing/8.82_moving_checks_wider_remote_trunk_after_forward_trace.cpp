#include "Mesh.h"

#include <algorithm>
#include <optional>
#include <vector>

namespace routing_engines
{

enum class RemotePath { short_detour, long_detour, long_with_local_relay };

static void checkWiderRemoteTrunk(bool displaced_output, RemotePath path = RemotePath::short_detour)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    const bool long_route = path != RemotePath::short_detour;
    const bool typed_takeoff = path == RemotePath::long_with_local_relay;
    Mesh mesh(18, long_route ? 91 : 44);
    constexpr Coord driver{10, 3};
    const Coord sink{10, long_route ? 84 : 40};
    constexpr Coord parent_tile{11, 3};
    std::vector<Coord> detour{{4, 5}};
    if (long_route)
        for (int y = 9; y < sink.y; y += 4)
            detour.emplace_back(y < 44 ? 4 : 10, y);
    else
        detour.insert(detour.end(), {{4, 9}, {4, 13}, {4, 17}, {4, 21},
                                    {10, 24}, {10, 28}, {10, 32}, {10, 36}});
    detour.push_back(sink);
    auto &source = mesh.cell(driver, "driver", {{"I0", false}, {"O", true}});
    auto &load = mesh.cell(sink, "sink", {{"I0", false}});
    auto &parent_driver = mesh.cell(parent_tile, "parent", {{"O", true}});
    auto &signal = mesh.net(source, "O", load, "I0", "request");
    auto &trigger = mesh.net(parent_driver, "O", source, "I0", "enclosing_move");
    auto request = mesh.task(signal, source, load);
    const auto parent = mesh.task(trigger, parent_driver, source);
    const auto parent_route = mesh.line({parent_tile, driver});
    Route expected{mesh.pin(driver, output_local, true),
        mesh.jump(driver, detour.front(), output_local, anchor_node, 0, true)};
    for (size_t hop = 1; hop < detour.size(); ++hop)
        expected.push_back(mesh.jump(detour[hop - 1], detour[hop], anchor_node));
    mesh.ground(expected, sink, anchor_node);
    if (typed_takeoff)
    {
        constexpr int relay = 43;
        const auto takeoff = expected[1].jump;
        mesh.tile(driver).cb_type->local_src[output_local].nodes.clearBit(takeoff);
        mesh.arc(driver, CB_NODE_LOCAL, output_local, CB_NODE_LOCAL, relay);
        mesh.arc(driver, CB_NODE_LOCAL, relay, CB_NODE_SRC, takeoff);
    }

    const Coord decoy_end{10, sink.y - 1};
    constexpr int first_lane_dst = 80, lanes = 12;
    const auto first_decoy = mesh.jump(decoy_end, sink, first_lane_dst, 12);
    const auto second_decoy = mesh.jump(decoy_end, sink, first_lane_dst, 13, 1);
    for (int lane = 1; lane < lanes; ++lane)
    {
        mesh.arc(decoy_end, CB_NODE_DST, first_lane_dst + lane, CB_NODE_SRC, first_decoy.jump);
        mesh.arc(decoy_end, CB_NODE_DST, first_lane_dst + lane, CB_NODE_SRC, second_decoy.jump);
    }
    for (int y = sink.y - 15; y < decoy_end.y; ++y)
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
    require(std::ranges::any_of(router.failure_decisions, [typed_takeoff](const auto &event)
    {
        const auto phase = typed_takeoff ? "phase=source_remote_typed" : "phase=source_remote_wider_arrivals";
        return event.contains(phase) && event.contains("success=true");
    }), "the remote trunk skipped its bounded placed proof");
    require(request.from->coord == driver && request.to->coord == sink &&
            router.route_stats.preempt_success == 0,
            "the placed trunk moved an endpoint or displaced another route");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(parent), parent_route);
    mesh.audit();
}
// Complete a remote trunk within the distance-based JUMP and shared state limits.
// Called by case882() for Moving Trunks and Moving Destinations.

void case882()
{
    checkWiderRemoteTrunk(false);
    checkWiderRemoteTrunk(true);
    checkWiderRemoteTrunk(true, RemotePath::long_detour);
    checkWiderRemoteTrunk(true, RemotePath::long_with_local_relay);
}
// Verify the wider placed proof in both Moving stages, including a long displaced route.
// Called by runRoutingEngineRegression() for 8.82_moving_checks_wider_remote_trunk_after_forward_trace.

} // namespace routing_engines
