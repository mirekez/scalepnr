#include "ReplacementWork.h"
#include "RouteReplacementBudget.h"

namespace routing_engines
{

void checkPlacedReplacementBudget(bool moving_trunk, bool input_landing)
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
    Route replacement;
    if (moving_trunk)
    {
        // Thirteen JUMPs keep this earlier branch beyond the twelve-level replacement pass.
        replacement = {original[0], original[1],
                       mesh.jump(retained, {6, 3}, anchor_node),
                       mesh.jump({6, 3}, {5, 3}, anchor_node),
                       mesh.jump({5, 3}, {5, 4}, anchor_node),
                       mesh.jump({5, 4}, {6, 4}, anchor_node),
                       mesh.jump({6, 4}, {7, 4}, anchor_node),
                       mesh.jump({7, 4}, {8, 4}, anchor_node),
                       mesh.jump({8, 4}, {8, 6}, anchor_node),
                       mesh.jump({8, 6}, {8, 7}, anchor_node),
                       mesh.jump({8, 7}, {9, 7}, anchor_node),
                       mesh.jump({9, 7}, {10, 7}, anchor_node),
                       mesh.jump({10, 7}, {10, 8}, anchor_node),
                       mesh.jump({10, 8}, {11, 8}, anchor_node),
                       mesh.jump({11, 8}, owner_sink, anchor_node)};
        mesh.ground(replacement, owner_sink, anchor_node);
    }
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
        if (input_landing)
        {
            const pnr::route_detail::RouteReplacementBudget budget(4 * pnr::route_detail::moving_trace_budget);
            require(router.replacePreemptedRoutes(requester, cuts, {}),
                    "the input proof lost its enclosing placement budget for a single transit route");
            require(work(Engine::preemption_replacement) - before > allowance,
                    "the input bypass did not exercise the individual route limit");
            expectPath(mesh.route(owner), replacement);
            mesh.audit();
            return;
        }
        require(pnr::provePreemptionReplacements(router, cuts, requested, false),
                "the preview missed the replacement from the earlier branch");
        const auto expanded = work(Engine::preemption_replacement) - before;
        require(expanded > allowance, "the preview used only " + std::to_string(expanded) + " states");
        expectPath(mesh.route(owner), original);
    }
    const auto takeoff = [&]
    {
        return pnr::RouteDesign::preemptTakeoff(&router, requested[1], requester, true,
                                                nullptr, false, false, requested);
    };
    // Try the same occupied JUMP with and without a caller-supplied replacement budget.
    // Called by checkPlacedReplacementBudget().
    {
        const pnr::route_detail::RouteReplacementBudget budget(allowance);
        const auto before = work(Engine::preemption_replacement);
        require(!takeoff(), "the cut exceeded the caller's replacement allowance");
        const auto expanded = work(Engine::preemption_replacement) - before;
        require(expanded == allowance,
                "the refused occupied replacement used " + std::to_string(expanded) + " states");
        require(!takeoff() && work(Engine::preemption_replacement) - before == allowance,
                "a second proof started after the placed search spent its work allowance");
        require(!router.route_stage_failed && router.route_stats.preempt_success == 0 &&
                router.pending_route_todo.empty(), "the exhausted cut changed the stage or published work");
        expectPath(mesh.route(owner), original);
    }
    if (moving_trunk)
    {
        const auto before = work(Engine::preemption_replacement);
        require(takeoff(), "the fixed Takeoff lost the replacement proved during placement");
        require(work(Engine::preemption_replacement) - before > allowance,
                "the fixed Takeoff did not exercise the former stage limit");
        expectPath(mesh.route(owner), replacement);
    }
    require(!scope.finish(false), "the Takeoff alone reported a completed connection");
    mesh.audit();
}
// Verify that replacement proofs use the caller's budget and can finish without a stage cap.
// Called by case56() and case848().

void case56()
{
    checkPlacedReplacementBudget(false, false);
}
// Check the replacement cutoff in ordinary Fanouts.
// Called by runRoutingEngineRegression() for 5.6_fanout_limits_replacement_work.

} // namespace routing_engines
