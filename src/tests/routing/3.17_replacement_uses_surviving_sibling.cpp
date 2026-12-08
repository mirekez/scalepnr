#include "Mesh.h"

namespace routing_engines
{

static void checkSurvivingSibling(bool add_long_retained_route, bool needs_seven_tiles = false)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, sink{8, 4}, owner_source{4, 7};
    constexpr Coord fork{5, 6}, original_relay{7, 5}, sibling_relay{7, 7}, sibling_sink{8, 7};
    constexpr int request_dst = 41, original_dst = 42, sibling_dst = 43, bypass_dst = 44, joint = 63;
    auto requester = connection(mesh, source, sink);
    Route requested{mesh.pin(source, output_local, true),
                    mesh.jump(source, sink, output_local, request_dst, 0, true)};
    mesh.ground(requested, sink, request_dst, input_local, joint);

    auto &driver = mesh.cell(owner_source, "owner", {{"O", true}});
    auto &load = mesh.cell(sink, "displaced_input", {{"I1", false}});
    auto &other_load = mesh.cell(sibling_sink, "surviving_input", {{"I0", false}});
    auto &net = mesh.net(driver, "O", load, "I1", "branched_source");
    mesh.net(driver, "O", other_load, "I0", "branched_source");
    const auto victim = mesh.task(net, driver, load, "I1");
    auto sibling = mesh.task(net, driver, other_load);
    Route original{mesh.pin(owner_source, output_local, true),
                   mesh.jump(owner_source, fork, output_local, landing_node, 0, true),
                   mesh.jump(fork, original_relay, landing_node),
                   mesh.jump(original_relay, sink, landing_node, original_dst)};
    mesh.ground(original, sink, original_dst, secondary_local, joint);

    Route surviving{original[0], original[1], mesh.jump(fork, sibling_relay, landing_node, sibling_dst)};
    Route bypass{surviving[0], surviving[1], surviving[2]};
    if (needs_seven_tiles)
    {
        constexpr Coord turn{1, 7};
        bypass.push_back(mesh.jump(sibling_relay, turn, sibling_dst, landing_node));
        bypass.push_back(mesh.jump(turn, sink, landing_node, bypass_dst));
    }
    else
        bypass.push_back(mesh.jump(sibling_relay, sink, sibling_dst, bypass_dst));
    mesh.ground(bypass, sink, bypass_dst, secondary_local);
    surviving.push_back(mesh.jump(sibling_relay, sibling_sink, sibling_dst));
    mesh.ground(surviving, sibling_sink, landing_node);

    if (add_long_retained_route)
    {
        const auto detour = mesh.line({original_relay, {6, 5}, {5, 5}, {4, 5}, {4, 4},
                                       {4, 3}, {5, 3}, {6, 3}, {7, 3}, sink},
                                      landing_node, secondary_local);
        // The first hop of mesh.line() starts at a LOCAL. This detour starts
        // from the arrival that the displaced branch already owns.
        mesh.arc(original_relay, CB_NODE_DST, landing_node, CB_NODE_SRC, detour[1].jump);
    }

    mesh.tile(sink).tile_type->pin_map.nodes[{"LUT6", "I0", 7}].setBit(background_input);
    mesh.finalize();
    mesh.store(victim, original);
    auto &router = mesh.router;
    require(router.routeFanoutTask(sibling), "could not establish the surviving sibling branch");
    expectPath(mesh.route(sibling), surviving);
    mesh.audit();

    router.moving_stage = router.moving_trunks_stage = true;
    router.route_preemption_enabled = true;
    std::string reason;
    const bool connected = router.routeWithDriverMoving(requester, nullptr, &reason,
        nullptr, nullptr, nullptr, nullptr, /*fixed_endpoints=*/true);
    require(connected, "could not prove the replacement from an intact sibling branch: " + reason);
    expectPath(mesh.route(requester), requested);
    expectPath(mesh.route(victim), bypass);
    expectPath(mesh.route(sibling), surviving);
    require(router.pending_route_todo.empty(), "replacement queued surviving routing work");
    mesh.audit();

    const auto sibling_binding = net.findRouteBinding(sibling.from, sibling.to, sibling.from_port,
                                                       sibling.to_port, sibling.net_name);
    require(fpga::unrouteNetRoute(net, sibling_binding.index), "could not remove the original sibling");
    expectPath(mesh.route(victim), bypass);
    mesh.audit();
}
// Verify that a sibling can supply a live prefix and later transfer its leases to the replacement.
// Called by case317() with a competing original prefix and with an outward sibling detour.

void case317()
{
    checkSurvivingSibling(false);
    checkSurvivingSibling(true);
    checkSurvivingSibling(false, true);
}
// Require the sibling route when it competes with an earlier prefix or needs seven Tiles of overshoot.
// Called by runRoutingEngineRegression() for 3.17_replacement_uses_surviving_sibling.

} // namespace routing_engines
