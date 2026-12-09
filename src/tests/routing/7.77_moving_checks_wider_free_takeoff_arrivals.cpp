#include "Mesh.h"

#include <algorithm>
#include <array>

namespace routing_engines
{
static void checkWiderPlacedTakeoff(bool held_sink)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(28, 25);
    constexpr Coord driver{9, 19}, sibling{9, 22}, sink{23, 5};
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "retained_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    auto trunk = mesh.task(*request.net, *request.from, other);
    const auto trunk_path = mesh.line({driver, sibling});
    Route expected;
    if (held_sink)
    {
        constexpr int alternate_output = 11;
        auto &tile = mesh.tile(driver);
        tile.tile_type->pin_map.output_nodes[tile.getNodeNum("LUT6", "O", request.from->pos)].setBit(alternate_output);
        tile.cb_type->local_output_nodes.setBit(alternate_output);
        expected = mesh.line({driver, {4, 15}, {3, 14}, {3, 10}, {10, 7}, {16, 5}, sink}, alternate_output);
    }
    else
        expected = mesh.line({driver, {3, 15}, {3, 10}, {10, 7}, {16, 5}, sink});
    const int lanes = held_sink ? 3 : 8;
    constexpr int decoy_dst = 80;
    constexpr std::array decoy{Coord{22, 6}, Coord{20, 8}, Coord{18, 10}, Coord{16, 12},
                               Coord{14, 14}, Coord{12, 16}, Coord{10, 18}, Coord{8, 20}};
    Route false_terminal{mesh.jump(decoy.front(), sink, decoy_dst, decoy_dst)};
    mesh.ground(false_terminal, sink, decoy_dst);
    for (size_t step = 1; step < decoy.size(); ++step)
        for (int lane = 0; lane < lanes; ++lane)
        {
            const auto exit = mesh.jump(decoy[step], decoy[step - 1], decoy_dst, decoy_dst + lane, lane);
            for (int arrival = 1; arrival < lanes; ++arrival)
                mesh.arc(decoy[step], CB_NODE_DST, decoy_dst + arrival, CB_NODE_SRC, exit.jump);
        }
    mesh.finalize();
    mesh.store(trunk, trunk_path);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    if (held_sink)
        router.moving_input_cells.insert(request.to);
    const auto wider_before = work(Engine::moving_trunk);
    require(traceMovingConnection(router, request, false, MovingForwardProbe::before_endpoint_relocation),
            "the existing output could not reach the sink through the wider corridor");
    require(router.routeTaskIsComplete(request) && request.from->coord == driver && request.to->coord == sink,
            "the wider Takeoff must complete with both endpoints held");
    if (held_sink)
    {
        require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
        {
            return event.contains("phase=source_wider_arrivals") && event.contains("wider_suffix=true") &&
                event.contains("success=true");
        }), "the reserved wider probe excluded the ordinary first arrival");
        require(work(Engine::moving_trunk) - wider_before <= full_search_states_per_hop / 2,
                "the wider suffix exceeded its share of the placed Takeoff allowance");
    }
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(trunk), trunk_path);
    mesh.audit();
}
// Prove a remote Fanout through a first or later JUMP that needs the wider corridor.
// Called by case777() for the ordinary and held Fanouts.
// Each decoy lane provides a distinct physical arrival and set of downstream exits.

void case777()
{
    checkWiderPlacedTakeoff(false);
    checkWiderPlacedTakeoff(true);
}
// Verify that the reserved wider probe can join the mapped output's required first arrival.
// Called by runRoutingEngineRegression() for 7.77_moving_checks_wider_free_takeoff_arrivals.

}
