#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
void case8126()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(16, 10);
    constexpr Coord source{1, 4}, target{13, 4};
    auto &driver = mesh.cell(source, "driver", {{"O", true}}, true);
    auto &sink = mesh.cell(target, "sink", {{"I0", false}}, true);
    auto &net = mesh.net(driver, "O", sink, "I0", "trigger");
    auto trigger = mesh.task(net, driver, sink);
    constexpr int lanes = 6;
    for (int x = 6; x < target.x; ++x)
        for (int lane = 0; lane < lanes; ++lane)
            for (int input = 0; input < lanes; ++input)
                mesh.jump({x, 4}, {x + 1, 4}, landing_node + input, landing_node + lane, lane);
    for (int lane = 0; lane < lanes; ++lane)
        mesh.arc(target, CB_NODE_DST, landing_node + lane, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    auto &router = mesh.router;
    startMovingStageTimers(router);
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(&sink);
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    const auto start = work(Engine::moving_trunk);
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason, nullptr, nullptr,
                                                        nullptr, &failure);
    const auto expanded = work(Engine::moving_trunk) - start;
    require(!connected && !failure.published_move && !router.routeStageSearchCancelled(),
            "Moving must reject the unreachable input within its deadlines");
    require(expanded > full_search_states_per_hop && expanded <= moving_trace_budget,
            "unexpected work across the free Groundings: " + std::to_string(expanded));
    require(driver.coord == source && sink.coord == target, "an endpoint moved without a route");
    router.moving_input_cells.erase(&sink);
    mesh.audit();
}
// Exercise the total free placement allowance across several Groundings at one held sink.
// Called by runRoutingEngineRegression() for 8.126_moving_bounds_free_scan_at_held_sink.
// Each layer needs actual JUMPs and switch connections to exercise the backward trace.
} // namespace routing_engines
