#include "Mesh.h"
#include "MovingLimits.h"

#include <array>

namespace routing_engines
{
static void checkDisconnectedHeldInput()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(20, 10);
    constexpr Coord source_site{0, 5}, sink_site{18, 5};
    auto &source = mesh.cell(source_site, "movable_driver", {{"O", true}}, true);
    auto &sink = mesh.cell(sink_site, "held_input", {{"I0", false}});
    sink.outline.fixed = true;
    auto &net = mesh.net(source, "O", sink, "I0", "held_input");
    auto input = mesh.task(net, source, sink);

    for (int x = 2; x < sink_site.x; ++x)
        for (int lane = 0; lane < 4; ++lane)
        {
            const auto jump = mesh.jump({x, 5}, {x + 1, 5}, landing_node, landing_node + lane, lane);
            for (int arrival = 1; arrival < 4; ++arrival)
                mesh.arc({x, 5}, CB_NODE_DST, landing_node + arrival, CB_NODE_SRC, jump.jump);
        }
    for (int lane = 0; lane < 4; ++lane)
        mesh.arc(sink_site, CB_NODE_DST, landing_node + lane, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    auto &router = mesh.router;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_stage = true;
    router.moving_input_cells.insert(&sink);
    startMovingStageTimers(router);
    std::string reason;
    pnr::RouteDesign::MovingConnectionFailure failure;
    const auto before = work(Engine::moving_trunk);
    const bool complete = router.routeWithDriverMoving(input, nullptr, &reason, nullptr, nullptr, nullptr, &failure);
    const auto states = work(Engine::moving_trunk) - before;
    router.moving_input_cells.erase(&sink);
    require(!complete && !router.routeStageSearchCancelled() && source.coord == source_site && sink.coord == sink_site,
            "the disconnected held input must return without changing its placement");
    require(states <= moving_trace_budget && states > fixed_trace_budget,
            "the free scan must keep the held-input placement allowance");
    mesh.audit();
}
// Exercise the shared driver-placement allowance for a disconnected input during Moving destinations.
// Called by case8158() before the check with a reachable new driver site.

static void checkRemotePlacedProofLeavesWorkForDriverMove()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(26, 13);
    constexpr Coord original{0, 5}, new_driver{17, 5}, sink_site{18, 5};
    constexpr Coord wide_landing{6, 11};
    auto &source = mesh.cell(original, "movable_driver", {{"O", true}}, true);
    auto &sink = mesh.cell(sink_site, "held_input", {{"I0", false}});
    sink.outline.fixed = true;
    mesh.packable(new_driver);
    auto &net = mesh.net(source, "O", sink, "I0", "held_remote_input");
    auto input = mesh.task(net, source, sink);

    mesh.jump(original, wide_landing, output_local, landing_node, 0, true);
    for (const auto &lane : {std::array{wide_landing.x, 24, wide_landing.y},
                             std::array{2, sink_site.x, sink_site.y}})
        for (int x = lane[0]; x < lane[1]; ++x)
        {
            const Coord from{x, lane[2]};
            for (int output = 0; output < 4; ++output)
            {
                const auto jump = mesh.jump(from, {x + 1, lane[2]}, landing_node, landing_node + output, output);
                for (int landing = 1; landing < 4; ++landing)
                    mesh.arc(from, CB_NODE_DST, landing_node + landing, CB_NODE_SRC, jump.jump);
            }
            const int exit = jumpIndexForDelta(1, 0, 0);
            for (int local = 300; local < 500; ++local)
            {
                mesh.arc(from, CB_NODE_DST, landing_node, CB_NODE_LOCAL, local);
                mesh.arc(from, CB_NODE_LOCAL, local, CB_NODE_SRC, exit);
            }
        }
    const auto expected = mesh.line({new_driver, sink_site});
    for (int landing = 1; landing < 4; ++landing)
        mesh.arc(sink_site, CB_NODE_DST, landing_node + landing, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    auto &router = mesh.router;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_stage = true;
    router.moving_input_cells.insert(&sink);
    startMovingStageTimers(router);
    std::string reason;
    pnr::RouteDesign::MovingConnectionFailure failure;
    const bool complete = router.routeWithDriverMoving(input, nullptr, &reason, nullptr, nullptr, nullptr, &failure);
    router.moving_input_cells.erase(&sink);
    require(complete && !router.routeStageSearchCancelled(),
            "the disconnected placed proof left no work for a reachable driver site. " + reason);
    require(source.coord == new_driver && sink.coord == sink_site, "the held input must keep its sink in place");
    expectPath(mesh.route(input), expected);
    mesh.audit();
}
// Leave states for a reachable driver placement after a wide mapped Takeoff fails to connect the held input.
// Called by case8158() after the fully disconnected held input.
// The two disjoint corridors contain distinct logical from/to node pairs at each Crossbar.

void case8158()
{
    checkDisconnectedHeldInput();
    checkRemotePlacedProofLeavesWorkForDriverMove();
}
// Check the held-input allowance when placement fails and when a free replacement site exists.
// Called by runRoutingEngineRegression() for 8.158_moving_bounds_held_fanout_input_scan.
} // namespace routing_engines
