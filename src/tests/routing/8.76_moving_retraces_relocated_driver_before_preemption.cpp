#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case876()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(30, 25);
    constexpr Coord original_driver{25, 22}, selected_driver{11, 10}, sink{15, 16};
    constexpr Coord occupied_approach{12, 13}, incumbent_driver{16, 16};
    constexpr int occupied_dst = 76, incumbent_dst = 77, incumbent_alternate = 78, shared_joint = 51;
    auto request = connection(mesh, original_driver, sink);
    mesh.packable(selected_driver);

    const auto free_route = mesh.line({selected_driver, {5, 10}, {5, 12}, {12, 16}, sink});
    const auto selected_exit = mesh.jump(selected_driver, occupied_approach, output_local, landing_node, 1, true);
    mesh.jump(occupied_approach, sink, selected_exit.dst, occupied_dst);
    mesh.arc(sink, CB_NODE_DST, occupied_dst, CB_NODE_JOINT, shared_joint);
    mesh.arc(sink, CB_NODE_JOINT, shared_joint, CB_NODE_LOCAL, input_local);

    auto &sender = mesh.cell(incumbent_driver, "incumbent_driver", {{"O", true}});
    auto &receiver = mesh.cell(sink, "incumbent_input", {{"I1", false}});
    auto &net = mesh.net(sender, "O", receiver, "I1", "incumbent");
    const auto incumbent = mesh.task(net, sender, receiver, "I1");
    Route occupied_route{mesh.pin(incumbent_driver, output_local, true),
        mesh.jump(incumbent_driver, sink, output_local, incumbent_dst, 0, true)};
    mesh.ground(occupied_route, sink, incumbent_dst, secondary_local, shared_joint);
    mesh.jump(incumbent_driver, sink, output_local, incumbent_alternate, 1, true);
    mesh.arc(sink, CB_NODE_DST, incumbent_alternate, CB_NODE_LOCAL, secondary_local);
    mesh.finalize();
    mesh.store(incumbent, occupied_route);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    std::string reason;
    pnr::RouteDesign::MovingConnectionFailure enclosing_move;
    require(router.routeWithDriverMoving(request, nullptr, &reason, nullptr, nullptr, nullptr,
                                          &enclosing_move), reason);
    require(request.from->coord == selected_driver && request.to->coord == sink,
            "the retrace did not keep the selected driver and the enclosing sink");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &entry)
    {
        return entry.contains("phase=held_fixed_wider_takeoff") &&
               entry.contains("placement_hops=2 success=true");
    }), "the fixed driver missed the free four-JUMP route after the occupied placement proof");
    require(router.route_stats.preempt_success == 0, "the moved input displaced the incumbent");
    expectPath(mesh.route(request), free_route);
    expectPath(mesh.route(incumbent), occupied_route);
    mesh.audit();
}
// Check that a free fixed retrace can use two more JUMPs and preserve an incumbent Grounding route.
// Called by runRoutingEngineRegression() for 8.76_moving_retraces_relocated_driver_before_preemption.

} // namespace routing_engines
