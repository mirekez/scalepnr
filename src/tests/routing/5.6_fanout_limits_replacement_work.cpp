#include "ReplacementWork.h"
#include "RouteReplacementBudget.h"

namespace routing_engines
{

void checkPlacedReplacementBudget(bool moving_trunk)
{
    using namespace fpga;
    Mesh mesh(16, 10);
    constexpr Coord driver{3, 3}, retained{7, 3}, cut{12, 4}, requester_arrival{13, 4};
    constexpr Coord requester_sink{13, 6}, owner_sink{12, 8};
    constexpr int entry = 70;
    auto requester = connection(mesh, cut, requester_sink);
    requester.fanout = true;
    auto owner = connection(mesh, driver, owner_sink);
    const auto requested = mesh.line({cut, requester_arrival, requester_sink});
    Route original{mesh.pin(driver, output_local, true),
                   mesh.jump(driver, retained, output_local, anchor_node, 0, true),
                   mesh.jump(retained, cut, anchor_node, entry),
                   mesh.jump(cut, requester_arrival, entry),
                   mesh.jump(requester_arrival, owner_sink, anchor_node)};
    mesh.ground(original, owner_sink, anchor_node);
    addReplacementWork(mesh, cut, entry, owner_sink);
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
