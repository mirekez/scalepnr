#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
void case8158()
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
// Called by runRoutingEngineRegression() for 8.158_moving_bounds_held_fanout_input_scan.
} // namespace routing_engines
