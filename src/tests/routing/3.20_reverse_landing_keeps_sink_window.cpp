#include "Mesh.h"

namespace routing_engines
{
namespace
{

// Check the four-JUMP return from the forward DST with the relay inside or outside the sink window.
// Called by case320() for the free route and the overshoot control.
void checkSinkWindow(int relay_y, bool reachable)
{
    using namespace fpga;
    Mesh mesh(18, 20);
    constexpr Coord source{8, 5}, anchor{8, 6}, sink{8, 10};
    const Coord first_relay{8, relay_y}, second_relay{7, relay_y};
    constexpr Coord last_relay{7, 10};
    const auto task = connection(mesh, source, sink);
    const auto expected = mesh.line({source, anchor, first_relay, second_relay, last_relay, sink});
    mesh.finalize();

    auto &target = mesh.tile(sink);
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 16);
    size_t work = 128;
    auto proof = pnr::visitLanding({target, NodeMask{0, 1} << input_local, packedInputJointReservations(target, task.to, task.to_port)},
        pnr::LandingAnchor{mesh.tile(anchor), expected[1].dst},
        {.max_depth = 4, .radius = 16, .index = &index, .expansions_left = &work});
    require(proof.success == reachable,
            reachable ? "Landing rejected a relay inside the sink window"
                      : "Landing reached a relay outside both endpoint windows");
    if (!reachable)
        return;

    Route route{expected[0], expected[1]};
    route.insert(route.end(), proof.fragments.begin(), proof.fragments.end());
    expectPath(route, expected);
    mesh.store(task, std::move(route));
    mesh.audit();
}

// Check fixed and Moving traces when a shorter Landing would leave the Forward bounds.
// Called by case320().
void checkPlacedTakeoffKeepsForwardBounds(bool moving)
{
    using namespace fpga;
    Mesh mesh(10, 10);
    constexpr Coord source{8, 2}, anchor{5, 5}, sink{1, 2};
    constexpr Coord outside{5, 8};
    auto task = connection(mesh, source, sink);
    const auto expected = mesh.line({source, anchor, {4, 6}, {4, 5}, sink});
    Route shorter{mesh.jump(anchor, outside, anchor_node, 70, 2),
                  mesh.jump(outside, sink, 70, 71, 2)};
    mesh.ground(shorter, sink, 71);
    mesh.finalize();

    if (moving)
    {
        auto &router = mesh.router;
        router.moving_stage = router.moving_trunks_stage = true;
        router.route_progress_stage = pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
        require(pnr::route_detail::visitMovingConnection(router, task, false),
                "Moving failed to Ground the free Takeoff inside the Forward bounds");
        expectPath(mesh.route(task), expected);
    }
    else
    {
        Route route;
        require(fixedTrace(mesh, task, source, output_local, route),
                "Fixed routing failed to Ground the free Takeoff inside the Forward bounds");
        expectPath(route, expected);
        fpga::releaseRouteLeases(route);
    }
    mesh.audit();
}

} // namespace

// Verify that a direction switch rebuilds Landing within the applicable Forward and sink bounds.
// Called by runRoutingEngineRegression() for 3.20_reverse_landing_keeps_sink_window.
void case320()
{
    checkSinkWindow(12, true);
    checkSinkWindow(16, false);
    checkPlacedTakeoffKeepsForwardBounds(false);
    checkPlacedTakeoffKeepsForwardBounds(true);
}

} // namespace routing_engines
