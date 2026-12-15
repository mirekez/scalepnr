#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case7105()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(24, 76);
    constexpr Coord driver{12, 73}, sink{12, 4}, parent_driver{13, 4};
    auto &from = mesh.cell(driver, "remote_driver", {{"O", true}});
    auto &held = mesh.cell(sink, "held_sink", {{"I0", false}, {"I1", false}});
    auto &parent_from = mesh.cell(parent_driver, "parent_driver", {{"O", true}});
    auto request = mesh.task(mesh.net(from, "O", held, "I0", "request"), from, held);
    const auto parent = mesh.task(mesh.net(parent_from, "O", held, "I1", "parent"),
                                  parent_from, held, "I1");
    const auto expected = mesh.line({driver, {12, 69}, {12, 65}, {12, 61}, {12, 57}, {12, 53},
        {12, 49}, {12, 45}, {12, 41}, {5, 40}, {5, 36}, {5, 32}, {5, 28}, {5, 24},
        {5, 20}, {11, 16}, {12, 12}, {12, 8}, sink});

    // This disconnected ingress looks shorter from Grounding. Each JUMP has many
    // possible local predecessors, none of which reaches the placed driver.
    constexpr int dense_arrival = 23, parent_arrival = 38;
    Coord downstream = sink;
    for (int y = 10; y <= 64; y += 6)
    {
        const Coord upstream{12, y};
        const auto jump = mesh.jump(upstream, downstream, dense_arrival, dense_arrival, 1);
        for (int joint = 100; joint < 3900; ++joint)
            mesh.arc(upstream, CB_NODE_JOINT, joint, CB_NODE_SRC, jump.jump);
        downstream = upstream;
    }
    mesh.arc(sink, CB_NODE_DST, dense_arrival, CB_NODE_LOCAL, input_local);
    Route parent_route{mesh.pin(parent_driver, output_local, true),
        mesh.jump(parent_driver, sink, output_local, parent_arrival, 1, true)};
    mesh.ground(parent_route, sink, parent_arrival, secondary_local);
    mesh.finalize();
    mesh.store(parent, parent_route);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(&held);
    pnr::RouteDesign::ActiveRouteRequest enclosing(router, parent, true);
    require(router.reconnectPlacedConnection(request, MovingForwardProbe::protected_endpoint),
            "the held remote input missed a sparse driver path behind dense reverse ingress");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_wider_outgoing_proof") && event.contains("success=true");
    }), "the fixture did not reach the wider route from its driver");
    expectPath(mesh.route(request), expected);
    require(enclosing.finish(true) && held.coord == sink && from.coord == driver &&
            router.route_stats.preempt_success == 0,
            "the wider free route changed the held placements or displaced an incumbent");
    expectPath(mesh.route(parent), parent_route);
    mesh.audit();
}
// Reconnect a sparse held route while its Grounding has a large disconnected predecessor component.
// Called by runRoutingEngineRegression() for 7.105_moving_traces_wider_held_route_from_driver.

} // namespace routing_engines
