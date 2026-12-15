#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
static void checkFeedbackOwner(bool displaced)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(30, 10);
    constexpr Coord driver_at{4, 4}, sink_at{24, 5};
    constexpr Coord first_tile{5, 4}, corridor_end{18, 4};
    constexpr int first_lane = 80, track_a = 90, track_b = 91;
    auto &driver = mesh.cell(driver_at, "held_driver", {{"O", true}, {"I0", false}}, true);
    auto &sink = mesh.cell(sink_at, "moving_sink", {{"O", true}, {"I0", false}}, true);
    auto &request = mesh.net(driver, "O", sink, "I0", "moving_input");
    auto &feedback = mesh.net(sink, "O", driver, "I0", "feedback");
    auto task = mesh.task(request, driver, sink);
    auto output = mesh.task(feedback, sink, driver);

    // Exhaust the forward probe on a pair of tracks disconnected from the sink.
    for (int lane = 0; lane < 9; ++lane)
    {
        const int arrival = first_lane + lane;
        mesh.jump(driver_at, first_tile, output_local, arrival, lane, true);
        mesh.jump(first_tile, {6, 4}, arrival, track_a);
        mesh.jump(first_tile, {6, 4}, arrival, track_b, 1);
    }

    for (int x = 6; x < corridor_end.x; ++x)
        for (int arrival : {track_a, track_b})
        {
            mesh.jump({x, 4}, {x + 1, 4}, arrival, track_a);
            mesh.jump({x, 4}, {x + 1, 4}, arrival, track_b, 1);
        }

    mesh.arc(corridor_end, CB_NODE_DST, track_a, CB_NODE_LOCAL, 181);
    mesh.arc(corridor_end, CB_NODE_DST, track_b, CB_NODE_LOCAL, 182);

    const auto forward = mesh.line({driver_at, {3, 6}, {9, 6}, {15, 6}, {21, 6}, sink_at},
                                   output_local, input_local, 10);
    const auto reverse = mesh.line({sink_at, {18, 5}, {12, 5}, {6, 5}, driver_at},
                                   output_local, input_local, 1);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    startMovingStageTimers(router);
    router.moving_input_cells.insert(&sink);
    std::vector inputs{task};
    std::vector<Task> outputs;
    if (displaced)
        outputs.push_back(output);
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    const auto before = work(Engine::moving_trunk);
    require(router.moveInputSources(inputs, &reason, failure, false, outputs), reason);
    require(work(Engine::moving_trunk) > before, "the input bypassed driverMoving");
    expectPath(mesh.route(task), forward);
    require(router.routeTaskIsComplete(output) == !displaced,
            displaced ? "the nested route claimed the enclosing output"
                      : "the nested route skipped an input absent from the enclosing outputs");
    require(router.rerouteMovedOutputs(outputs, &reason, failure), reason);
    expectPath(mesh.route(output), reverse);
    expectPath(mesh.route(task), forward);
    mesh.audit();
}
// Check that only explicitly displaced feedback remains with the enclosing move.
// Called by case8107() with and without an enclosing output.

void case8107()
{
    checkFeedbackOwner(true);
    checkFeedbackOwner(false);
}
// Reconnect feedback at the call that owns it and check both paths.
// Called by runRoutingEngineRegression() for 8.107_moving_reconnects_feedback_in_enclosing_move.
} // namespace routing_engines
