#include "Mesh.h"

namespace routing_engines
{

void case517()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord driver{7, 6}, branch{7, 4}, sink{8, 4};
    constexpr Coord detour{0, 5}, requester{9, 4};
    constexpr int occupied_joint = 60, return_dst = 81, alternate_dst = 82;
    auto request = connection(mesh, requester, sink);
    auto &victim_driver = mesh.cell(driver, "transit_driver", {{"O", true}});
    auto &victim_sink = mesh.cell(sink, "transit_sink", {{"I1", false}});
    auto &victim_net = mesh.net(victim_driver, "O", victim_sink, "I1", "transit");
    const auto victim = mesh.task(victim_net, victim_driver, victim_sink, "I1");

    Route original{mesh.pin(driver, output_local, true),
        mesh.jump(driver, branch, output_local, landing_node, 0, true),
        mesh.jump(branch, sink, landing_node)};
    mesh.ground(original, sink, landing_node, secondary_local, occupied_joint);
    Route replacement{original[0], original[1], mesh.jump(branch, detour, landing_node),
        mesh.jump(detour, branch, landing_node, return_dst),
        mesh.jump(branch, sink, return_dst, alternate_dst, 1)};
    mesh.ground(replacement, sink, alternate_dst, secondary_local);
    Route requested{mesh.pin(requester, output_local, true),
        mesh.jump(requester, sink, output_local, 83, 0, true)};
    mesh.ground(requested, sink, 83, input_local, occupied_joint);
    mesh.finalize();
    mesh.store(victim, original);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    const std::vector<RouteCutNode> cuts{{sink, CB_NODE_JOINT, occupied_joint}};
    require(router.replacePreemptedRoutes(request, cuts, requested),
            "an earlier retained DST could not try its free seven-Tile bypass");
    mesh.store(request, requested);
    expectPath(mesh.route(victim), replacement);
    expectPath(mesh.route(request), requested);
    mesh.audit();
}
// Prove a free wider bypass from an earlier DST when the final prefix arrives on the sink Crossbar.
// Called by runRoutingEngineRegression() for 5.17_replacement_widens_earlier_retained_prefix.

} // namespace routing_engines
