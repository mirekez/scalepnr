#include "Mesh.h"

namespace routing_engines
{

static void checkRemoteDriver(bool moving_trunks, bool relay_connected)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(24, 12);
    constexpr Coord driver{20, 1}, sink{7, 8}, relay{8, 6}, alternate{8, 8}, upstream{21, 1};
    constexpr int relay_local = 43, alternate_arrival = 46;
    auto &source = mesh.cell(driver, "driver", {{"I0", false}, {"O", true}}, true);
    auto &load = mesh.cell(sink, "held_sink", {{"I0", false}});
    auto request = mesh.task(mesh.net(source, "O", load, "I0", "request"), source, load);

    auto &input = mesh.cell(upstream, "input", {{"O", true}});
    input.outline.fixed = true;
    auto feed = mesh.task(mesh.net(input, "O", source, "I0", "feed"), input, source);
    const auto feed_path = mesh.line({upstream, driver});
    const auto placed_path = mesh.line({driver, {19, 2}, {15, 3}, {12, 4}, relay, {1, 7}, sink});
    const auto &departure = placed_path[5];
    mesh.tile(relay).cb_type->dst_src[departure.local].nodes.clearBit(departure.jump);
    mesh.arc(relay, CB_NODE_DST, departure.local, CB_NODE_LOCAL, relay_local);
    if (relay_connected)
        mesh.arc(relay, CB_NODE_LOCAL, relay_local, CB_NODE_SRC, departure.jump);

    mesh.packable(alternate);
    Route short_path{mesh.pin(alternate, output_local, true),
        mesh.jump(alternate, sink, output_local, alternate_arrival, 2, true)};
    mesh.ground(short_path, sink, alternate_arrival);
    Route alternate_feed;
    if (!relay_connected)
        alternate_feed = mesh.line({upstream, alternate});
    mesh.finalize();
    mesh.store(feed, feed_path);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.moving_trunks_stage = moving_trunks;
    router.route_progress_stage = moving_trunks ? MOVING_TRUNKS_STAGE_INDEX : MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(&load);
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    const bool connected = router.routeWithDriverMoving(request, nullptr, &reason, nullptr,
                                                        nullptr, nullptr, &failure);
    require(active.finish(connected), reason);
    require(source.coord == (relay_connected ? driver : alternate) && load.coord == sink,
            "the held input selected the wrong driver site");
    require(router.routeTaskIsComplete(request) && router.routeTaskIsComplete(feed),
            "the driver must finish both its input and output in the active request");
    expectPath(mesh.route(request), relay_connected ? placed_path : short_path);
    expectPath(mesh.route(feed), relay_connected ? feed_path : alternate_feed);
    mesh.audit();
}
// Require the six-JUMP placed output when relocation loses the input, and allow a legal move otherwise.
// Called by case8190() for a sink held by either Moving stage.

void case8190()
{
    checkRemoteDriver(true, true);
    checkRemoteDriver(false, true);
    checkRemoteDriver(true, false);
    checkRemoteDriver(false, false);
}
// Check remote held inputs with the production overshoot limits and both placement outcomes.
// Called by runRoutingEngineRegression() for 8.190_moving_keeps_remote_driver_with_routed_input.

} // namespace routing_engines
