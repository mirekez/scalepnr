#include "Mesh.h"
#include "RouteReplacementBudget.h"

namespace routing_engines
{

void case522()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord source{2, 4}, departure{3, 4}, contested{4, 5};
    constexpr Coord rejoin{6, 4}, crowded{4, 4}, sink{6, 2};
    constexpr Coord requester{3, 6}, bypass_first{2, 5}, bypass_last{4, 6};
    constexpr int departure_dst = 72, contested_dst = 73, rejoin_dst = 74;
    constexpr int requester_dst = 75, short_dst = 76, bypass_dst = 77;
    const auto request = connection(mesh, requester, contested);
    const auto incumbent = connection(mesh, source, sink);
    const Route prefix{mesh.pin(source, output_local, true),
        mesh.jump(source, departure, output_local, departure_dst, 0, true)};
    const auto paired = mesh.jump(departure, contested, departure_dst, contested_dst);
    const auto old_return = mesh.jump(contested, rejoin, contested_dst, rejoin_dst);
    Route tail{mesh.jump(rejoin, crowded, rejoin_dst, 80),
        mesh.jump(crowded, {5, 3}, 80),
        mesh.jump({5, 3}, crowded, landing_node, 81),
        mesh.jump(crowded, {5, 2}, 81),
        mesh.jump({5, 2}, crowded, landing_node, 82),
        mesh.jump(crowded, sink, 82)};
    mesh.ground(tail, sink, landing_node);
    auto original = prefix;
    original.insert(original.end(), {paired, old_return});
    original.insert(original.end(), tail.begin(), tail.end());

    mesh.jump(departure, crowded, departure_dst, 83);
    mesh.jump(crowded, contested, 83, short_dst);
    mesh.arc(contested, CB_NODE_DST, short_dst, CB_NODE_SRC, old_return.jump);
    auto expected = prefix;
    expected.push_back(mesh.jump(departure, bypass_first, departure_dst));
    expected.push_back(mesh.jump(bypass_first, bypass_last, landing_node));
    expected.push_back(mesh.jump(bypass_last, contested, landing_node, bypass_dst));
    mesh.arc(contested, CB_NODE_DST, bypass_dst, CB_NODE_SRC, old_return.jump);
    auto final_jump = old_return;
    final_jump.local = bypass_dst;
    expected.push_back(final_jump);
    expected.insert(expected.end(), tail.begin(), tail.end());

    auto final_request = paired;
    final_request.local = requester_dst;
    mesh.arc(departure, CB_NODE_DST, requester_dst, CB_NODE_SRC, paired.jump);
    Route requested{mesh.pin(requester, output_local, true),
        mesh.jump(requester, departure, output_local, requester_dst, 0, true), final_request};
    mesh.ground(requested, contested, contested_dst);
    fillTilePinEndpoint(requested.front(), *request.from, request.from_port, TILE_PIN_OUTPUT);
    fillTilePinEndpoint(requested.back(), *request.to, request.to_port, TILE_PIN_INPUT);
    mesh.finalize();
    mesh.store(incumbent, original);
    require(pnr::combinatorialRouteVisitsValid(original), "the original tail exceeds the visit limit");

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    const std::vector<RouteCutNode> cuts{{departure, CB_NODE_SRC, paired.jump},
                                        {contested, CB_NODE_DST, paired.dst}};
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const auto released = previewNetRouteCut(*incumbent.net, 0, cuts);
    const RouteReplacementBudget budget(128);
    const bool replaced = pnr::commitPreparedRouteWithPreemption(requested, released, [&]
    {
        return router.replacePreemptedRoutes(request, cuts, requested);
    });
    require(replaced, "the free detour must rejoin the incumbent after the shorter detour exceeds the visit limit");
    const auto &route = mesh.route(incumbent);
    expectPath(route, expected);
    require(pnr::combinatorialRouteVisitsValid(route), "the replacement exceeded the Tile visit limit");
    require(route[route.size() - tail.size()].type == Wire::WIRE_CROSSBAR,
            "the untouched downstream route was searched again");

    request.to->wires.push_back(std::move(requested));
    const size_t binding = attachNetRoute(*request.net, *request.to, 0, request.from, request.to,
                                          request.from_port, request.to_port, request.net_name);
    registerNetRouteTiles(*request.net, request.to->wires.front(), binding);
    mesh.audit();
    require(active.finish(replaced), "the paired Grounding left unfinished routing work");
}
// Pick a legal detour when the shorter return would exceed visits already used by the retained tail.
// Called by runRoutingEngineRegression() for 5.22_preemption_counts_retained_tail_visits.

} // namespace routing_engines
