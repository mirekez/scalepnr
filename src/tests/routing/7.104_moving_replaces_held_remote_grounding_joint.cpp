#include "Mesh.h"

#include <optional>

namespace routing_engines
{
namespace
{

void checkHeldRemoteGrounding(bool has_bypass, bool fanout = false, bool protected_source = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(28, 72);
    constexpr Coord driver{12, 69}, sink{12, 4}, parent_driver{13, 4};
    auto &from = mesh.cell(driver, "remote_driver", {{"O", true}});
    auto &held = mesh.cell(sink, "held_sink", {{"I0", false}, {"I1", false}});
    auto &parent_from = mesh.cell(parent_driver, "parent_driver", {{"O", true}});
    auto request = mesh.task(mesh.net(from, "O", held, "I0", "held_input"), from, held);
    const auto parent = mesh.task(mesh.net(parent_from, "O", held, "I1", "parent"),
                                  parent_from, held, "I1");
    const auto path = mesh.line({driver, {12, 65}, {12, 61}, {12, 57}, {12, 53}, {12, 49},
        {12, 45}, {12, 41}, {5, 40}, {5, 36}, {5, 32}, {5, 28}, {5, 24},
        {5, 20}, {11, 16}, {12, 12}, {12, 8}, sink});
    constexpr int contested = 10, second = 17, third = 3, parent_arrival = 38;
    mesh.tile(sink).cb_type->dst_local[landing_node].nodes.clearBit(input_local);
    mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_JOINT, contested);
    mesh.arc(sink, CB_NODE_JOINT, contested, CB_NODE_JOINT, second);
    mesh.arc(sink, CB_NODE_JOINT, second, CB_NODE_JOINT, third);
    mesh.arc(sink, CB_NODE_JOINT, third, CB_NODE_LOCAL, input_local);
    Route parent_route{mesh.pin(parent_driver, output_local, true),
        mesh.jump(parent_driver, sink, output_local, parent_arrival, 1, true)};
    mesh.ground(parent_route, sink, parent_arrival, secondary_local);

    constexpr Coord owner_source{15, 7}, rejoin{12, 3}, owner_sink{12, 1}, bypass{11, 5};
    constexpr int owner_entry = 70, owner_exit = 71;
    auto owner = connection(mesh, owner_source, owner_sink);
    const auto first = mesh.jump(owner_source, sink, output_local, owner_entry, 0, true);
    const auto occupied = mesh.jump(sink, rejoin, owner_entry, owner_exit, 0, false, contested);
    const auto tail = mesh.jump(rejoin, owner_sink, owner_exit);
    Route incumbent{mesh.pin(owner_source, output_local, true), first, occupied, tail};
    mesh.ground(incumbent, owner_sink, landing_node);
    Route replacement{incumbent[0], first};
    if (has_bypass)
    {
        replacement.push_back(mesh.jump(sink, bypass, owner_entry));
        replacement.push_back(mesh.jump(bypass, rejoin, landing_node, owner_exit));
        replacement.push_back(tail);
        mesh.ground(replacement, owner_sink, landing_node);
    }
    std::optional<Task> sibling;
    Route sibling_route;
    if (fanout)
    {
        constexpr Coord sibling_site{13, 69};
        auto &other = mesh.cell(sibling_site, "request_sibling", {{"I0", false}});
        mesh.net(from, "O", other, "I0", "held_input");
        sibling = mesh.task(*request.net, from, other);
        sibling_route = mesh.line({driver, sibling_site});
        request.fanout = true;
    }
    mesh.finalize();
    if (sibling)
        mesh.store(*sibling, sibling_route);
    mesh.store(parent, parent_route);
    mesh.store(owner, incumbent);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(&held);
    pnr::RouteDesign::ActiveRouteRequest enclosing(router, parent, true);
    const auto probe = fanout && !protected_source ? MovingForwardProbe::before_endpoint_relocation
                                                  : MovingForwardProbe::protected_endpoint;
    const bool complete = router.reconnectPlacedConnection(request, probe);
    require(complete == has_bypass,
            has_bypass ? "the held remote input missed its replaceable three-JOINT Grounding"
                       : "the held remote input displaced an incumbent with no replacement");
    require(router.routeTaskIsComplete(request) == complete &&
            router.route_stats.preempt_success == (has_bypass ? 1 : 0),
            "the remote proof published an unexpected preemption or route");
    if (complete)
    {
        const auto &actual = mesh.route(request);
        expectPath(actual, path);
        require(routeUsesNode(actual, mesh.tile(sink), CB_NODE_JOINT, contested, false, false) &&
                routeUsesNode(actual, mesh.tile(sink), CB_NODE_JOINT, second, false, false) &&
                routeUsesNode(actual, mesh.tile(sink), CB_NODE_JOINT, third, false, false),
                "the request did not retain the complete typed Grounding");
    }
    expectPath(mesh.route(owner), has_bypass ? replacement : incumbent);
    require(routeUsesNode(mesh.route(owner), mesh.tile(sink), CB_NODE_JOINT, contested, false, false) == !has_bypass,
            "the incumbent kept the wrong lease on the contested JOINT");
    require(enclosing.finish(true) && held.coord == sink && from.coord == driver,
            "the replacement changed the held placements or their enclosing move");
    expectPath(mesh.route(parent), parent_route);
    if (sibling)
        expectPath(mesh.route(*sibling), sibling_route);
    mesh.audit();
}
// Prove remote Grounding through an occupied transit JOINT and check both committed routes.
// Called by case7104() for trunks and Fanouts, including protected endpoint probes with and without detours.

} // namespace

void case7104()
{
    checkHeldRemoteGrounding(true);
    checkHeldRemoteGrounding(false);
    checkHeldRemoteGrounding(true, true);
    checkHeldRemoteGrounding(false, true);
    checkHeldRemoteGrounding(true, true, true);
    checkHeldRemoteGrounding(false, true, true);
}
// Check that a remote held input uses a typed Grounding only when its incumbent can reconnect.
// Called by runRoutingEngineRegression() for 7.104_moving_replaces_held_remote_grounding_joint.

} // namespace routing_engines
