#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
void case8138()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(12, 14);
    constexpr Coord upstream{2, 3}, driver_site{3, 2}, sink_site{3, 11};
    constexpr Coord other_driver{3, 8}, other_sink{3, 5};
    auto &source = mesh.cell(upstream, "source", {{"O", true}}, true);
    auto &driver = mesh.cell(driver_site, "driver", {{"I0", false}, {"O", true}}, true);
    auto &sink = mesh.cell(sink_site, "sink", {{"I0", false}}, true);
    mesh.packable(other_driver);
    mesh.packable(other_sink);

    auto &input_net = mesh.net(source, "O", driver, "I0", "completed_input");
    auto &trunk_net = mesh.net(driver, "O", sink, "I0", "trunk");
    const auto input = mesh.task(input_net, source, driver);
    auto trunk = mesh.task(trunk_net, driver, sink);
    const auto existing = mesh.line({upstream, driver_site});
    mesh.line({upstream, other_driver}, output_local, input_local, 1);
    mesh.line({other_driver, sink_site});
    const auto expected = mesh.line({driver_site, other_sink});
    mesh.finalize();
    mesh.store(input, existing);

    auto &router = mesh.router;
    startMovingStageTimers(router);
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    std::string reason;
    require(router.routeWithDriverMoving(trunk, nullptr, &reason), reason);
    require(!router.routeStageSearchCancelled() && router.routeTaskIsComplete(trunk) &&
            router.routeTaskIsComplete(input), "Moving left a connection unfinished");
    require(driver.coord == driver_site && sink.coord == other_sink,
            "Moving broke the completed driver input instead of moving the unconnected sink");
    expectPath(mesh.route(input), existing);
    expectPath(mesh.route(trunk), expected);
    mesh.audit();
}
// Keep the only completed input when a nearby trunk can be finished by moving its sink.
// Called by runRoutingEngineRegression() for 8.138_moving_preserves_single_input_for_nearby_trunk.
} // namespace routing_engines
