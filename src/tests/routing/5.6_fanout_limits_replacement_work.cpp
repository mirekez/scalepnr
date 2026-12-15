#include "Mesh.h"
#include "RouteReplacementBudget.h"

namespace routing_engines
{

void checkPlacedReplacementBudget(bool moving_trunk)
{
    using namespace fpga;
    Mesh mesh(16, 10);
    constexpr Coord driver{3, 3}, retained{7, 3}, cut{12, 4}, requester_arrival{13, 4};
    constexpr Coord requester_sink{13, 6}, owner_sink{12, 8}, outside{4, 5}, return_tile{5, 6};
    constexpr int entry = 70, lane_dst = 80, lanes = 8, bypass_dst = 75;
    auto requester = connection(mesh, cut, requester_sink);
    requester.fanout = true;
    auto owner = connection(mesh, driver, owner_sink);
    const auto requested = mesh.line({cut, requester_arrival, requester_sink});
    Route original{mesh.pin(driver, output_local, true),
                   mesh.jump(driver, retained, output_local, landing_node, 0, true),
                   mesh.jump(retained, cut, landing_node, entry),
                   mesh.jump(cut, requester_arrival, entry),
                   mesh.jump(requester_arrival, owner_sink, landing_node)};
    mesh.ground(original, owner_sink, landing_node);
    for (int to = 0; to < lanes; ++to)
    {
        mesh.jump(cut, {11, 5}, entry, lane_dst + to, to);
        for (int x = 11; x > 6; --x)
            for (int from = 0; from < lanes; ++from)
                mesh.jump({x, 5}, {x - 1, 5}, lane_dst + from, lane_dst + to, to);
        mesh.jump({6, 5}, outside, lane_dst + to);
    }
    mesh.jump(outside, return_tile, landing_node);
    mesh.jump(return_tile, owner_sink, landing_node, bypass_dst);
    mesh.arc(owner_sink, CB_NODE_DST, bypass_dst, CB_NODE_LOCAL, input_local);
    constexpr Coord dead_approach{9, 7};
    constexpr int dead_arrival = 65;
    const auto unrelated = mesh.jump(dead_approach, owner_sink, output_local, dead_arrival, 0, true);
    mesh.arc(owner_sink, CB_NODE_DST, dead_arrival, CB_NODE_LOCAL, input_local);
    for (int joint = 100; joint < 2500; ++joint)
        mesh.arc(dead_approach, CB_NODE_JOINT, joint, CB_NODE_SRC, unrelated.jump);
    mesh.finalize();
    mesh.store(owner, original);

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    router.moving_stage = router.moving_trunks_stage = moving_trunk;
    router.fanout_stage = !moving_trunk;
    router.route_progress_stage = moving_trunk ? pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX
                                               : pnr::route_detail::FANOUT_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest scope(router, requester, false);
    constexpr size_t allowance = 2 * pnr::route_detail::full_search_states_per_hop;
    if (moving_trunk)
    {
        std::vector<RouteCutNode> released, cuts;
        require(pnr::RouteDesign::preemptTakeoff(&router, requested[1], requester, true,
                                                 &released, false, false, requested, {}, &cuts),
                "the occupied Takeoff did not reach the replacement proof");
        const auto before = work(Engine::preemption_replacement);
        require(!pnr::provePreemptionReplacements(router, cuts, requested, false),
                "the preview accepted a Takeoff without a free replacement");
        const auto expanded = work(Engine::preemption_replacement) - before;
        require(expanded == allowance,
                "the preview without an enclosing allowance used " + std::to_string(expanded) + " states");
        expectPath(mesh.route(owner), original);
    }
    const pnr::route_detail::RouteReplacementBudget budget(allowance);
    const auto refuse = [&]
    {
        require(!pnr::RouteDesign::preemptTakeoff(&router, requested[1], requester, true,
                                                  nullptr, false, false, requested),
                "the cut was accepted without a free replacement for its owner");
    };
    const auto before = work(Engine::preemption_replacement);
    refuse();
    const auto expanded = work(Engine::preemption_replacement) - before;
    require(expanded == allowance,
            "the refused occupied replacement used " + std::to_string(expanded) + " states");
    refuse();
    require(work(Engine::preemption_replacement) - before == allowance,
            "a second proof started after the placed search spent its work allowance");
    require(!scope.finish(false), "the refused Takeoff reported a completed connection");
    require(!router.route_stage_failed && router.route_stats.preempt_success == 0 &&
            router.pending_route_todo.empty(), "the exhausted cut changed the stage or published work");
    expectPath(mesh.route(owner), original);
    mesh.audit();
}
// Check the Moving Trunks preview allowance and the shared placed-search allowance in both stages.
// Called by case56() and case848().

void case56()
{
    checkPlacedReplacementBudget(false);
}
// Check the replacement cutoff in ordinary Fanouts.
// Called by runRoutingEngineRegression() for 5.6_fanout_limits_replacement_work.

} // namespace routing_engines
