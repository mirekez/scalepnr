#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case874()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(30, 25);
    constexpr Coord original_driver{25, 22}, selected_driver{11, 10}, sink{15, 16};
    constexpr Coord protected_arrival{11, 11}, valid_approach{12, 13};
    constexpr Coord incumbent_driver{17, 17}, incumbent_anchor{16, 16};
    constexpr int protected_output = 99, blocked_arrival = 70;
    constexpr int occupied_dst = 76, incumbent_dst = 77, incumbent_alternate = 78, shared_joint = 51;
    auto request = connection(mesh, original_driver, sink);
    mesh.packable(selected_driver);

    auto &protected_driver = mesh.cell(selected_driver, "protected_driver", {{"O", true}}, false, "LUT6", 7);
    auto &protected_sink = mesh.cell(protected_arrival, "protected_sink", {{"I1", false}});
    auto &protected_net = mesh.net(protected_driver, "O", protected_sink, "I1", "protected");
    auto protected_route = mesh.task(protected_net, protected_driver, protected_sink, "I1");
    auto &resource = *mesh.tile(selected_driver).tile_type;
    resource.pin_map.output_nodes[mesh.tile(selected_driver).getNodeNum("LUT6", "O", 7)].setBit(protected_output);
    mesh.tile(selected_driver).cb_type->local_output_nodes.setBit(protected_output);
    Route protected_path{mesh.pin(selected_driver, protected_output, true),
        mesh.jump(selected_driver, protected_arrival, protected_output, blocked_arrival, 0, true)};
    mesh.ground(protected_path, protected_arrival, blocked_arrival, secondary_local);
    mesh.arc(selected_driver, CB_NODE_LOCAL, output_local, CB_NODE_SRC, protected_path[1].jump);
    // Both exits reach the leased DST. The second exit has an unleased SRC.
    mesh.jump(selected_driver, protected_arrival, output_local, blocked_arrival, 2, true);
    for (int lane = 0; lane < 6; ++lane)
    {
        const auto blocked = mesh.jump(protected_arrival, sink, blocked_arrival, 40 + lane, lane);
        mesh.arc(sink, CB_NODE_DST, blocked.dst, CB_NODE_LOCAL, input_local);
    }

    Route expected{mesh.pin(selected_driver, output_local, true),
        mesh.jump(selected_driver, valid_approach, output_local, landing_node, 1, true),
        mesh.jump(valid_approach, sink, landing_node, occupied_dst)};
    mesh.ground(expected, sink, occupied_dst, input_local, shared_joint);

    auto &sender = mesh.cell(incumbent_driver, "incumbent_driver", {{"O", true}});
    auto &receiver = mesh.cell(sink, "incumbent_input", {{"I1", false}});
    auto &net = mesh.net(sender, "O", receiver, "I1", "incumbent");
    const auto incumbent = mesh.task(net, sender, receiver, "I1");
    Route occupied_route{mesh.pin(incumbent_driver, output_local, true),
        mesh.jump(incumbent_driver, incumbent_anchor, output_local, landing_node, 0, true),
        mesh.jump(incumbent_anchor, sink, landing_node, incumbent_dst)};
    mesh.ground(occupied_route, sink, incumbent_dst, secondary_local, shared_joint);
    Route bypass{occupied_route[0], occupied_route[1],
        mesh.jump(incumbent_anchor, sink, landing_node, incumbent_alternate, 1)};
    mesh.ground(bypass, sink, incumbent_alternate, secondary_local);
    mesh.finalize();
    mesh.store(protected_route, protected_path);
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
            "the router changed the held sink or missed the selected driver position");
    require(router.route_stats.preempt_success == 1,
            "the router did not prove the single replaceable Grounding owner");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(protected_route), protected_path);
    expectPath(mesh.route(incumbent), bypass);
    mesh.audit();
    require(std::ranges::any_of(router.failure_decisions, [](const auto &entry)
    {
        return entry.contains("MOVING_TRUNK_TAKEOFF_PREVIEWS") && entry.contains("reused=");
    }), "the fixed driver queried the protected Takeoff again for each Grounding");
}
// Verify that Moving reuses declined Takeoff previews and completes an eligible Grounding replacement.
// Called by runRoutingEngineRegression() for 8.74_moving_reuses_declined_takeoff_previews.

} // namespace routing_engines
