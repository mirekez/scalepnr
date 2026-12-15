#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
void case8142()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(20, 10);
    constexpr Coord upstream_site{1, 3}, driver_site{14, 3}, sink_site{16, 3};
    constexpr Coord upstream_spare{13, 3}, driver_spare{16, 6};
    auto &source = mesh.cell(upstream_site, "source", {{"O", true}}, true);
    auto &driver = mesh.cell(driver_site, "driver", {{"I0", false}, {"O", true}}, true);
    auto &sink = mesh.cell(sink_site, "sink", {{"I0", false}}, true);
    mesh.packable(upstream_spare);
    mesh.packable(driver_spare);
    auto &input_net = mesh.net(source, "O", driver, "I0", "distant_input");
    auto &trunk_net = mesh.net(driver, "O", sink, "I0", "trunk");
    const auto input = mesh.task(input_net, source, driver);
    auto trunk = mesh.task(trunk_net, driver, sink);
    const auto expected_input = mesh.line({upstream_spare, driver_site});
    const auto expected_trunk = mesh.line({driver_site, sink_site});
    mesh.line({driver_spare, sink_site}, output_local, input_local, 1);
    mesh.line({upstream_spare, driver_spare}, output_local, input_local, 2);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(&sink);
    startMovingStageTimers(router);
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    const bool complete = router.routeWithDriverMoving(trunk, nullptr, &reason, nullptr, nullptr, nullptr, &failure);
    router.moving_input_cells.erase(&sink);
    require(complete && !router.routeStageSearchCancelled(), "the recursive trunk failed. " + reason);
    require(driver.coord == driver_site && source.coord == upstream_spare && sink.coord == sink_site,
            "the distant input displaced a driver that could already reach the held sink");
    require(router.routeTaskIsComplete(input) && router.routeTaskIsComplete(trunk),
            "Moving returned without both connections");
    expectPath(mesh.route(input), expected_input);
    expectPath(mesh.route(trunk), expected_trunk);
    mesh.audit();
}
// Connect a distant input while keeping the trunk from the original driver to a held sink.
// Called by runRoutingEngineRegression() for 8.142_moving_keeps_reached_driver_for_distant_input.
} // namespace routing_engines
