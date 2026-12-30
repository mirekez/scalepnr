#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
// Exercise the total free placement allowance across several Landings at one held sink.
// Called by case8127() for movable, active and enclosing-route drivers.
// Each layer needs actual JUMPs and switch connections to exercise the backward trace.
static void checkHeldSinkScan(bool hold_driver, bool routed_parent = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(16, 10);
    constexpr Coord source{1, 4}, target{13, 4};
    auto &driver = mesh.cell(source, "driver", {{"O", true}, {"I0", false}}, true);
    constexpr Coord previous{1, 5};
    auto &upstream = mesh.cell(previous, "upstream", {{"O", true}});
    auto &parent_net = mesh.net(upstream, "O", driver, "I0", "enclosing_trunk");
    const auto parent = mesh.task(parent_net, upstream, driver);
    const auto parent_route = mesh.line({previous, source});
    auto &sink = mesh.cell(target, "sink", {{"I0", false}}, true);
    auto &net = mesh.net(driver, "O", sink, "I0", "trigger");
    auto trigger = mesh.task(net, driver, sink);
    constexpr int lanes = 6;
    for (int x = 6; x < target.x; ++x)
        for (int lane = 0; lane < lanes; ++lane)
            for (int input = 0; input < lanes; ++input)
                mesh.jump({x, 4}, {x + 1, 4}, anchor_node + input, anchor_node + lane, lane);
    for (int lane = 0; lane < lanes; ++lane)
        mesh.arc(target, CB_NODE_DST, anchor_node + lane, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    auto &router = mesh.router;
    mesh.store(parent, parent_route);
    std::optional<pnr::RouteDesign::ActiveRouteRequest> enclosing;
    if (routed_parent)
        enclosing.emplace(router, parent, true);
    startMovingStageTimers(router);
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(&sink);
    if (hold_driver)
        router.moving_input_cells.insert(&driver);
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    const auto start = work(Engine::moving_trunk);
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason, nullptr, nullptr,
                                                        nullptr, &failure);
    const auto expanded = work(Engine::moving_trunk) - start;
    require(!connected && !failure.published_move && !router.routeStageSearchCancelled(),
            "Moving must reject the unreachable input within its deadlines");
    require(expanded > full_search_states_per_hop && expanded <= moving_trace_budget,
            "unexpected work across the free Landings: " + std::to_string(expanded));
    require(driver.coord == source && sink.coord == target, "an endpoint moved without a route");
    require(router.moving_input_cells.contains(&driver) == hold_driver &&
            router.moving_input_cells.contains(&sink), "the nested search changed its parent's held cells");
    router.moving_input_cells.erase(&driver);
    router.moving_input_cells.erase(&sink);
    require(router.routeTaskIsComplete(parent), "the search broke the enclosing trunk");
    mesh.audit();
}

// Bound the reverse scan whether or not the caller also holds the driver.
// Called by runRoutingEngineRegression() for 8.127_moving_bounds_free_scan_at_held_sink.
void case8127()
{
    checkHeldSinkScan(false);
    checkHeldSinkScan(true);
    checkHeldSinkScan(false, true);
}
} // namespace routing_engines
