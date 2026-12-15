#include "Mesh.h"

namespace routing_engines
{

void case8136()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord old_driver{1, 1}, old_sink{6, 4};
    constexpr Coord driver_site{4, 4}, sink_site{6, 6};
    auto &driver = mesh.cell(old_driver, "driver", {{"I0", false}, {"O", true}}, true);
    auto &sink = mesh.cell(old_sink, "feedback_sink", {{"I0", false}, {"O", true}}, true);
    mesh.packable(driver_site);
    mesh.packable(sink_site);

    auto &trigger_net = mesh.net(driver, "O", sink, "I0", "trunk");
    auto request = mesh.task(trigger_net, driver, sink);
    auto &feedback_net = mesh.net(sink, "O", driver, "I0", "feedback");
    const auto feedback = mesh.task(feedback_net, sink, driver);
    const auto former_feedback = mesh.line({old_sink, old_driver});
    mesh.line({driver_site, old_sink});
    const auto new_feedback = mesh.line({sink_site, driver_site});
    const auto new_trunk = mesh.line({driver_site, sink_site});
    mesh.finalize();
    mesh.store(feedback, former_feedback);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.route_suffix_depth_limit = 1;
    std::string reason;
    pnr::RouteDesign::MovingConnectionFailure failure;
    const bool complete = router.routeWithDriverMoving(request, nullptr, &reason, nullptr,
                                                        nullptr, nullptr, &failure);
    require(complete, reason);
    require(driver.coord == driver_site && sink.coord == sink_site,
            "Moving did not take the last driver site and reconnect the feedback sink");
    require(router.routeTaskIsComplete(request) && router.routeTaskIsComplete(feedback),
            "Moving lost a route while finishing the last placement");
    expectPath(mesh.route(request), new_trunk);
    expectPath(mesh.route(feedback), new_feedback);
    mesh.audit();
}
// Finish the last driver placement when routing its feedback input moves the original sink.
// Called by runRoutingEngineRegression() for 8.136_moving_accepts_reconnected_feedback_sink.

}
