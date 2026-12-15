#include "Mesh.h"
#include "MovingLimits.h"

#include <algorithm>

namespace routing_engines
{
namespace
{

void checkWiderContinuation()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord driver{9, 9}, first_arrival{8, 7}, sink{7, 0};
    constexpr Coord sibling{8, 8};
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "routed_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto retained = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, {8, 9}, sibling});
    const auto expected = mesh.line({driver, first_arrival, {1, 7}, {0, 6}, {0, 4}, {0, 2}, sink});
    mesh.finalize();
    mesh.store(retained, trunk);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    const bool connected = tracePlacedMovingFixture(router, request, true,
                                                 MovingForwardProbe::before_endpoint_relocation);
    require(connected, "Moving Trunks missed the held input's free wider route");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(retained), trunk);
    mesh.audit();
}
// Reconnect a held input whose free path needs wider bounds after the first JUMP.
// Called by case865() to verify the wider continuation from the placed driver.

void checkWiderTakeoffAfterNarrowLimit(bool held_sink)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord driver{1, 1}, sink{8, 1}, sibling{3, 0};
    constexpr Coord first_arrival{2, 2}, wider_arrival{2, 7}, final_approach{6, 7};
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "routed_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto retained = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, {2, 1}, sibling});
    const auto expected = mesh.line({driver, first_arrival, wider_arrival, final_approach, sink});

    constexpr int decoy_landing_base = 70, lane_base = 100, lanes = 15;
    mesh.arc(sink, CB_NODE_JOINT, 61, CB_NODE_JOINT, 62);
    mesh.arc(sink, CB_NODE_JOINT, 62, CB_NODE_JOINT, 63);
    mesh.arc(sink, CB_NODE_JOINT, 63, CB_NODE_LOCAL, input_local);
    for (int row = 1; row <= 5; ++row)
    {
        const Coord approach{7, row};
        const int landing = decoy_landing_base + row;
        const auto exit = mesh.jump(approach, sink, lane_base, landing, 1);
        mesh.arc(sink, CB_NODE_DST, landing, CB_NODE_JOINT, 61);
        for (int lane = 0; lane < lanes; ++lane)
        {
            mesh.arc(approach, CB_NODE_DST, lane_base + lane, CB_NODE_SRC, exit.jump);
            for (int x = 3; x < approach.x; ++x)
            {
                const auto edge = mesh.jump({x, row}, {x + 1, row}, lane_base, lane_base + lane, lane);
                for (int arrival = 1; arrival < lanes; ++arrival)
                    mesh.arc({x, row}, CB_NODE_DST, lane_base + arrival, CB_NODE_SRC, edge.jump);
            }

        }

    }

    mesh.finalize();
    mesh.store(retained, trunk);
    auto &router = mesh.router;
    router.moving_stage = true;
    router.moving_trunks_stage = held_sink;
    router.route_progress_stage = held_sink ? MOVING_TRUNKS_STAGE_INDEX : MOVING_DESTINATIONS_STAGE_INDEX;
    if (held_sink)
        router.moving_input_cells.insert(request.to);
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    require(active.finish(traceMovingConnection(router, request, true, MovingForwardProbe::before_endpoint_relocation)),
            "the placed Fanout missed a free wider Takeoff after its narrow proof exhausted");
    if (held_sink)
    {
        require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
        {
            return event.contains("phase=source_wider_arrivals") && event.contains("wider_suffix=true") &&
                   event.contains("success=true");
        }), "the held Fanout did not use the reserved wider suffix work");
    }
    else
    {
        require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
        {
            return event.contains("phase=source_backward") && event.contains("wide_takeoff=false") &&
                   event.contains("wider_untried=true");
        }), "the ordinary proof must spend its allowance after seeing a wider JUMP");
        require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
        {
            return event.contains("phase=source_backward") && event.contains("wide_takeoff=true") &&
                   event.contains("success=true");
        }), "the Fanout did not use the wider placed Backward proof");
    }
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(retained), trunk);
    require(request.from->coord == driver && request.to->coord == sink,
            "the wider Takeoff moved an endpoint");
    mesh.audit();
}
// Check a wider mapped Takeoff when the narrow Backward proof spends its allowance on typed decoys.
// Called by case865() for a held Trunk input and a Fanout before placement can move.

} // namespace

void case865()
{
    checkWiderContinuation();
    checkWiderTakeoffAfterNarrowLimit(true);
    checkWiderTakeoffAfterNarrowLimit(false);
}
// Verify wider placed Fanout routes that need extra reach at and after Takeoff.
// Called by runRoutingEngineRegression() for 8.65_moving_trunks_reconnects_held_input_in_wider_corridor.

} // namespace routing_engines
