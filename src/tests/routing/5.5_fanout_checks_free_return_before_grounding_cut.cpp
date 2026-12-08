#include "Mesh.h"

namespace routing_engines
{

void case55()
{
    using namespace fpga;
    Mesh mesh(18, 14);
    constexpr Coord driver{9, 10}, sink{9, 9}, sibling{9, 8}, turn{2, 9}, owner_driver{9, 7};
    constexpr int owner_arrival = 73, returning_dst = 74, occupied_joint = 61, owner_bypass = 62;

    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "completed_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, sink, sibling});

    auto &owner = mesh.cell(owner_driver, "grounding_owner", {{"O", true}});
    auto &load = mesh.cell(sink, "owner_sink", {{"I1", false}});
    auto &net = mesh.net(owner, "O", load, "I1", "occupied_grounding");
    const auto incumbent = mesh.task(net, owner, load, "I1");
    Route original{mesh.pin(owner_driver, output_local, true),
                   mesh.jump(owner_driver, sink, output_local, owner_arrival, 0, true)};
    mesh.ground(original, sink, owner_arrival, secondary_local, occupied_joint);
    mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_JOINT, occupied_joint);
    mesh.arc(sink, CB_NODE_JOINT, occupied_joint, CB_NODE_LOCAL, input_local);
    mesh.arc(sink, CB_NODE_DST, owner_arrival, CB_NODE_JOINT, owner_bypass);
    mesh.arc(sink, CB_NODE_JOINT, owner_bypass, CB_NODE_LOCAL, secondary_local);

    Route expected{trunk[0], trunk[1], mesh.jump(sink, turn, landing_node),
                   mesh.jump(turn, sink, landing_node, returning_dst)};
    mesh.ground(expected, sink, returning_dst);
    mesh.finalize();
    mesh.store(trunk_task, trunk);
    mesh.store(incumbent, original);

    auto &router = mesh.router;
    router.fanout_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::FANOUT_STAGE_INDEX;
    require(router.routeNetTask(request), "Fanouts could not ground the retained branch");
    require(router.route_stats.preempt_success == 0, "Fanouts displaced the live Grounding owner before the free return");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(trunk_task), trunk);
    require(mesh.route(incumbent).at(2).joint == occupied_joint, "the owner's Grounding lease changed");
    mesh.audit();
}
// Keep the Grounding owner when a free return from the retained DST fits within seven Tiles.
// Called by runRoutingEngineRegression() for 5.5_fanout_checks_free_return_before_grounding_cut.

} // namespace routing_engines
