#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
void case8155()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(20, 10);
    constexpr Coord upstream_site{1, 3}, driver_site{12, 3}, sink_site{16, 3};
    constexpr Coord clear_site{15, 3}, busy_site{16, 5};
    constexpr Coord transit_driver_site{16, 7}, transit_load_site{19, 5};
    constexpr int transit_input = 76;
    auto &upstream = mesh.cell(upstream_site, "upstream", {{"O", true}}, true);
    auto &driver = mesh.cell(driver_site, "trunk_driver", {{"I0", false}, {"O", true}}, true);
    auto &sink = mesh.cell(sink_site, "trunk_sink", {{"I0", false}});
    auto &transit_driver = mesh.cell(transit_driver_site, "transit_driver", {{"O", true}});
    auto &transit_load = mesh.cell(transit_load_site, "transit_load", {{"I0", false}});
    upstream.outline.fixed = sink.outline.fixed = true;
    transit_driver.outline.fixed = transit_load.outline.fixed = true;
    mesh.packable(clear_site);
    mesh.packable(busy_site);

    auto &input_net = mesh.net(upstream, "O", driver, "I0", "distant_input");
    auto &trunk_net = mesh.net(driver, "O", sink, "I0", "trigger");
    auto &transit_net = mesh.net(transit_driver, "O", transit_load, "I0", "transit");
    const auto input = mesh.task(input_net, upstream, driver);
    auto trunk = mesh.task(trunk_net, driver, sink);
    const auto transit = mesh.task(transit_net, transit_driver, transit_load);
    const auto input_path = mesh.line({upstream_site, {3, 9}, {6, 9}, {9, 9}, {12, 9}, {15, 9}, clear_site},
                                      output_local, input_local, 4);
    const auto trunk_path = mesh.line({clear_site, sink_site});
    mesh.line({busy_site, sink_site}, output_local, input_local, 1);
    Route transit_path{mesh.pin(transit_driver_site, output_local, true),
                       mesh.jump(transit_driver_site, busy_site, output_local, transit_input, 5, true),
                       mesh.jump(busy_site, transit_load_site, transit_input, landing_node, 5)};
    mesh.ground(transit_path, transit_load_site, landing_node);
    mesh.arc(busy_site, CB_NODE_DST, transit_input, CB_NODE_LOCAL, input_local);
    mesh.finalize();
    mesh.store(transit, transit_path);
    require(canPreemptNetRouteFromNodes(transit_net, 0, {{busy_site, CB_NODE_DST, transit_input}}),
            "the second site must need a replacement proof for its eligible transit");

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    startMovingStageTimers(router);
    std::string reason;
    pnr::RouteDesign::MovingConnectionFailure failure;
    const bool complete = router.routeWithDriverMoving(trunk, nullptr, &reason, nullptr, nullptr, nullptr, &failure);
    require(complete && !router.routeStageSearchCancelled(), "Moving left a distant input open. " + reason);
    require(driver.coord == clear_site && upstream.coord == upstream_site && sink.coord == sink_site,
            "Moving failed to keep the first site with free input Grounding");
    require(router.routeTaskIsComplete(input) && router.routeTaskIsComplete(trunk),
            "Moving returned before finishing the input and the trunk");
    expectPath(mesh.route(input), input_path);
    expectPath(mesh.route(trunk), trunk_path);
    expectPath(mesh.route(transit), transit_path);
    mesh.audit();
}
// Exercise the free backward Takeoff of a distant input after its placed Forward trace fails.
// Called by runRoutingEngineRegression() for 8.155_moving_tries_free_backward_for_distant_input.
} // namespace routing_engines
