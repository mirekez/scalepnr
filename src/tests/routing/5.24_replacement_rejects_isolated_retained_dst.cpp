#include "Mesh.h"

namespace routing_engines
{

static void checkRetainedReturn(bool enter_retained_dst)
{
    using namespace fpga;
    Mesh mesh(10, 10);
    constexpr Coord source{6, 8}, departure{7, 8}, contested{6, 6};
    constexpr Coord rejoin{6, 4}, sink{6, 0}, requester{5, 7};
    constexpr int lane_count = 12, first_decoy = 100, new_arrival = 85;
    const auto victim = connection(mesh, source, sink);
    const auto request = connection(mesh, requester, contested);
    const auto incumbent = mesh.line({source, departure, contested, rejoin, {6, 2}, sink});

    auto occupied_jump = incumbent[2];
    occupied_jump.local = new_arrival;
    mesh.arc(departure, CB_NODE_DST, new_arrival, CB_NODE_SRC, occupied_jump.jump);
    Route requested{mesh.pin(requester, output_local, true),
                    mesh.jump(requester, departure, output_local, new_arrival, 1, true),
                    occupied_jump};
    mesh.ground(requested, contested, anchor_node);

    for (int lane = 0; lane < lane_count; ++lane)
    {
        mesh.jump(departure, {7, 7}, anchor_node, first_decoy + lane, lane);
        for (int y = 7; y > 2; --y)
        {
            auto exit = mesh.jump({7, y}, {7, y - 1}, first_decoy, first_decoy + lane, lane);
            for (int relay = 1; relay < lane_count; ++relay)
                mesh.arc({7, y}, CB_NODE_DST, first_decoy + relay, CB_NODE_SRC, exit.jump);
        }
    }

    Route expected{incumbent[0], incumbent[1]};
    if (enter_retained_dst)
    {
        constexpr int bypass_arrival = 71;
        expected.push_back(mesh.jump(departure, {8, 7}, anchor_node, anchor_node, 14));
        expected.push_back(mesh.jump({8, 7}, contested, anchor_node, bypass_arrival, 14));
        auto rejoin_jump = incumbent[3];
        rejoin_jump.local = bypass_arrival;
        mesh.arc(contested, CB_NODE_DST, bypass_arrival, CB_NODE_SRC, rejoin_jump.jump);
        expected.push_back(rejoin_jump);
        expected.insert(expected.end(), incumbent.begin() + 4, incumbent.end());
    }
    else
    {
        expected.push_back(mesh.jump(departure, {8, 7}, anchor_node, anchor_node, 14));
        expected.push_back(mesh.jump({8, 7}, {8, 5}, anchor_node, anchor_node, 14));
        expected.push_back(mesh.jump({8, 5}, {8, 3}, anchor_node, anchor_node, 14));
        expected.push_back(mesh.jump({8, 3}, sink, anchor_node, 71, 14));
        mesh.ground(expected, sink, 71);
    }

    mesh.finalize();
    mesh.store(victim, incumbent);
    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    const std::vector<RouteCutNode> cuts{{departure, CB_NODE_SRC, occupied_jump.jump},
                                        {contested, CB_NODE_DST, occupied_jump.dst}};
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const auto before = work(Engine::preemption_replacement);
    const bool replaced = router.replacePreemptedRoutes(request, cuts, requested);
    const auto expanded = work(Engine::preemption_replacement) - before;
    require(replaced, "the victim must keep its tail or use the alternate sink entrance");
    mesh.store(request, requested);
    expectPath(mesh.route(victim), expected);
    expectPath(mesh.route(request), requested);
    require(expanded < 90, "used " + std::to_string(expanded) + " replacement expansions");
    require(active.finish(replaced), "the preemption left unfinished work");
    mesh.audit();
}
// Check a reachable return and an isolated retained DST with a separate sink path.
// Called by case524().

void case524()
{
    checkRetainedReturn(false);
    checkRetainedReturn(true);
}
// Check that endpoint preemption skips a disconnected retained return and keeps a legal one.
// Called by runRoutingEngineRegression() for 5.24_replacement_rejects_isolated_retained_dst.

}
