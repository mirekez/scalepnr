#include "Mesh.h"

namespace routing_engines
{

void case793()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord driver{7, 4}, sink{7, 5};
    constexpr Coord first_arrival{3, 4}, wide_arrival{0, 4}, relay_a{1, 6}, relay_b{4, 6};
    auto output = connection(mesh, driver, sink);
    const auto expected = mesh.line({driver, first_arrival, wide_arrival, relay_a, relay_b, sink});

    constexpr Coord parent_driver{7, 2}, parent_sink{8, 2};
    auto &parent_from = mesh.cell(parent_driver, "parent_driver", {{"O", true}});
    auto &parent_to = mesh.cell(parent_sink, "parent_sink", {{"I0", false}});
    auto &parent_net = mesh.net(parent_from, "O", parent_to, "I0", "parent");
    const auto parent = mesh.task(parent_net, parent_from, parent_to);
    const auto parent_route = mesh.line({parent_driver, parent_sink});
    mesh.finalize();
    mesh.store(parent, parent_route);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(output.from);
    pnr::RouteDesign::ActiveRouteRequest enclosing(router, parent, true);
    require(router.reconnectPlacedConnection(output, MovingForwardProbe::before_endpoint_relocation),
            "the nested move did not reconnect its output at the placed sink through the wider JUMP");
    require(enclosing.finish(true), "the enclosing trunk lost its completed route");
    require(output.from->coord == driver && output.to->coord == sink,
            "the fixed reconnection changed either placement");
    expectPath(mesh.route(output), expected);
    expectPath(mesh.route(parent), parent_route);
    require(router.route_stats.preempt_success == 0, "the free reconnection tried to take another route");
    mesh.audit();
}
// Reconnect a moved driver's output at the existing sink through a free JUMP in the wider corridor.
// Called by runRoutingEngineRegression() for 7.93_moving_reconnects_nested_output_in_wider_corridor.

} // namespace routing_engines
