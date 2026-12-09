#include "Mesh.h"
#include "RouteReplacementBudget.h"

#include <array>

namespace routing_engines
{

void case521()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord source{8, 3}, requester{9, 2}, relay{8, 2};
    constexpr Coord departure{7, 3}, contested{7, 4}, rejoin{7, 5}, sink{7, 9};
    constexpr int departure_dst = 72, contested_dst = 73, rejoin_dst = 74;
    constexpr int requester_dst = 75, bypass_dst = 76;
    const auto request = connection(mesh, requester, contested);
    const auto incumbent = connection(mesh, source, sink);
    const Route prefix{mesh.pin(source, output_local, true),
        mesh.jump(source, departure, output_local, departure_dst, 0, true)};
    const auto paired = mesh.jump(departure, contested, departure_dst, contested_dst);
    const auto old_return = mesh.jump(contested, rejoin, contested_dst, rejoin_dst);
    Route tail{mesh.jump(rejoin, {7, 6}, rejoin_dst),
        mesh.jump({7, 6}, {7, 7}, landing_node),
        mesh.jump({7, 7}, {7, 8}, landing_node),
        mesh.jump({7, 8}, sink, landing_node)};
    mesh.ground(tail, sink, landing_node);
    auto original = prefix;
    original.insert(original.end(), {paired, old_return});
    original.insert(original.end(), tail.begin(), tail.end());

    constexpr std::array detour{Coord{0, 4}, Coord{0, 5}, Coord{1, 5}, Coord{1, 6},
        Coord{0, 6}, Coord{0, 7}, Coord{1, 7}, Coord{1, 8}, Coord{0, 8}};
    auto expected = prefix;
    expected.push_back(mesh.jump(departure, detour.front(), departure_dst));
    for (size_t i = 1; i < detour.size(); ++i)
        expected.push_back(mesh.jump(detour[i - 1], detour[i], landing_node));
    expected.push_back(mesh.jump(detour.back(), contested, landing_node, bypass_dst));
    mesh.arc(contested, CB_NODE_DST, bypass_dst, CB_NODE_SRC, old_return.jump);
    auto final_jump = old_return;
    final_jump.local = bypass_dst;
    expected.push_back(final_jump);
    expected.insert(expected.end(), tail.begin(), tail.end());

    auto final_request = paired;
    final_request.local = requester_dst;
    mesh.arc(departure, CB_NODE_DST, requester_dst, CB_NODE_SRC, paired.jump);
    Route requested{mesh.pin(requester, output_local, true),
        mesh.jump(requester, relay, output_local, requester_dst, 0, true),
        mesh.jump(relay, departure, requester_dst, requester_dst), final_request};
    mesh.ground(requested, contested, contested_dst);
    fillTilePinEndpoint(requested.front(), *request.from, request.from_port, TILE_PIN_OUTPUT);
    fillTilePinEndpoint(requested.back(), *request.to, request.to_port, TILE_PIN_INPUT);
    mesh.finalize();
    mesh.store(incumbent, original);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    const std::vector<RouteCutNode> cuts{{departure, CB_NODE_SRC, paired.jump},
                                        {contested, CB_NODE_DST, paired.dst}};
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    auto released = previewNetRouteCut(*incumbent.net, 0, cuts);
    const RouteReplacementBudget budget(64);
    const bool replaced = pnr::commitPreparedRouteWithPreemption(requested, released, [&]
    {
        return router.replacePreemptedRoutes(request, cuts, requested);
    });
    require(replaced, "the return to the intact tail must fit the replacement allowance");
    expectPath(mesh.route(incumbent), expected);
    request.to->wires.push_back(std::move(requested));
    const size_t binding = attachNetRoute(*request.net, *request.to, 0, request.from, request.to,
                                          request.from_port, request.to_port, request.net_name);
    registerNetRouteTiles(*request.net, request.to->wires.front(), binding);
    mesh.audit();
    require(active.finish(replaced), "the paired Grounding left unfinished routing work");
}
// Cut one paired Grounding JUMP and rejoin an incumbent's intact tail after an eleven-JUMP detour.
// Called by runRoutingEngineRegression() for 5.21_preemption_keeps_tail_through_longer_return.

} // namespace routing_engines
