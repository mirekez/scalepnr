#include "ReplacementWork.h"
#include "RouteReplacementBudget.h"
#include "FastSearchReplacement.h"
#include "RouteSearchBudget.h"

#include <thread>

namespace routing_engines
{

// Verify that replacement proofs use the caller's budget and can finish without a stage cap.
// Called by case56() and case848().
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
    addReplacementWork(mesh, cut, entry, owner_sink, moving_trunk ? 3 : 8);
    Route replacement;
    if (moving_trunk)
    {
        // The short Landing pass saves work on the dense corridor. A fourth
        // arrival at (10,5) keeps the bypass beyond the fixed Takeoff budget.
        constexpr int first_lane = 80, lanes = 3, extra_arrival = first_lane + lanes;
        for (int lane = 0; lane < lanes; ++lane)
        {
            mesh.jump({11, 5}, {10, 5}, first_lane + lane, extra_arrival, lanes);
            mesh.jump({10, 5}, {9, 5}, extra_arrival, first_lane + lane, lane);
        }
        // The detour starts at the retained arrival and needs a deeper STEP than the decoy lanes.
        replacement = {original[0], original[1], original[2],
                       mesh.jump(cut, {7, 2}, entry),
                       mesh.jump({7, 2}, {8, 2}, anchor_node),
                       mesh.jump({8, 2}, {8, 3}, anchor_node),
                       mesh.jump({8, 3}, {9, 3}, anchor_node),
                       mesh.jump({9, 3}, {7, 4}, anchor_node),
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
        require(pnr::canTryPreemptingTakeoff(router, cuts, requested, false),
                "the preview missed the replacement from the retained arrival");
        const auto expanded = work(Engine::preemption_replacement) - before;
        require(expanded > allowance, "the preview used only " + std::to_string(expanded) + " states");
        expectPath(mesh.route(owner), original);
    }
    // Try the same occupied JUMP with and without a caller-supplied replacement budget.
    // Called by checkPlacedReplacementBudget().
    const auto takeoff = [&]
    {
        return pnr::RouteDesign::preemptTakeoff(&router, requested[1], requester, true,
                                                nullptr, false, false, requested);
    };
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
    else
    {
        const auto before = work(Engine::preemption_replacement);
        require(!takeoff(), "the closed corridor admitted a replacement");
        require(work(Engine::preemption_replacement) - before == pnr::RouteSearchBudget::default_state_limit,
                "unscoped replacement did not stop at the default root budget");
        expectPath(mesh.route(owner), original);
    }
    require(!scope.finish(false), "the Takeoff alone reported a completed connection");
    mesh.audit();
}

// Exercise the deadline before the first expansion and verify a new root starts with a fresh timer.
// Called by case56() after the unscoped replacement limit.
static void checkReplacementDeadline()
{
    using namespace fpga;
    Mesh mesh;
    const Coord start{1, 3}, sink{3, 3};
    const auto task = connection(mesh, start, sink);
    const auto path = mesh.line({start, sink});
    mesh.finalize();
    const rtl::NetRouteBinding binding{.from = task.from, .to = task.to,
                                      .from_port = task.from_port, .to_port = task.to_port};
    size_t work_left = 2 * pnr::RouteSearchBudget::default_state_limit;
    Route route{path.front()};
    // Keep the first cancellation callback inside the search timer even on an early return.
    // Called by checkReplacementDeadline() for the expired root and the fresh control.
    const auto search = [&](bool delay)
    {
        return pnr::visitAllFastReplacementPaths({start, CB_NODE_LOCAL, output_local}, {sink, CB_NODE_LOCAL, input_local},
            binding, {}, {}, {}, route, work_left, [&]
            {
                if (delay)
                    std::this_thread::sleep_for(std::chrono::milliseconds(1050));
                return delay;
            }, 10, nullptr, {});
    };
    bool expired = false;
    try
    {
        search(true);
    }
    catch (const pnr::RouteSearchTimeout &)
    {
        expired = true;
    }
    require(expired && route.size() == 1 && work_left == 2 * pnr::RouteSearchBudget::default_state_limit,
            "an interrupted root escaped the one-second deadline or published work");
    require(search(false) && route.size() > 1 && work_left < 2 * pnr::RouteSearchBudget::default_state_limit,
            "a new replacement root inherited the expired clock or skipped state accounting");
}

// Check the replacement cutoff in ordinary Fanouts.
// Called by runRoutingEngineRegression() for 5.6_fanout_limits_replacement_work.
void case56()
{
    checkReplacementDeadline();
    checkPlacedReplacementBudget(false, false);
}

} // namespace routing_engines
