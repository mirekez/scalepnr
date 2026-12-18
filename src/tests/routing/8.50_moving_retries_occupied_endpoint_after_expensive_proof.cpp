#include "ReplacementWork.h"
#include "RouteReplacementBudget.h"

namespace routing_engines
{

static void checkEndpointReplacementAllowance(bool nested)
{
    using namespace fpga;
    Mesh mesh(16, 10);
    constexpr Coord owner_source{3, 3}, retained{7, 3}, cut_tile{12, 4};
    constexpr Coord requester_arrival{13, 4}, requester_sink{13, 6}, owner_sink{12, 8};
    constexpr int entry = 70;
    auto requester = connection(mesh, cut_tile, requester_sink);
    auto owner = connection(mesh, owner_source, owner_sink);
    const auto requested = mesh.line({cut_tile, requester_arrival, requester_sink});
    Route original{mesh.pin(owner_source, output_local, true),
                   mesh.jump(owner_source, retained, output_local, anchor_node, 0, true),
                   mesh.jump(retained, cut_tile, anchor_node, entry),
                   mesh.jump(cut_tile, requester_arrival, entry),
                   mesh.jump(requester_arrival, owner_sink, anchor_node)};
    mesh.ground(original, owner_sink, anchor_node);
    addReplacementWork(mesh, cut_tile, entry, owner_sink);
    constexpr Coord alternate_arrival{12, 5}, alternate_sink{11, 7};
    constexpr int alternate_lane = 4, bypass_dst = 71;
    auto alternate_owner = connection(mesh, {10, 2}, alternate_sink);
    const auto alternate_path = mesh.line({{10, 2}, {11, 3}, cut_tile, alternate_arrival,
                                           alternate_sink}, output_local, input_local, alternate_lane);
    const auto &alternate_hop = alternate_path[3];
    const auto alternate_request = mesh.line({cut_tile, alternate_arrival, requester_sink},
                                             output_local, input_local, alternate_lane);
    const auto bypass = mesh.jump(alternate_hop.from, alternate_hop.to,
                                  alternate_hop.local, bypass_dst, 9);
    const auto bypass_exit = mesh.jump(alternate_arrival, alternate_sink, bypass_dst,
                                       anchor_node, alternate_lane);
    mesh.finalize();
    mesh.store(owner, original);
    mesh.store(alternate_owner, alternate_path);

    auto &router = mesh.router;
    router.route_preemption_enabled = router.moving_stage = router.moving_trunks_stage = true;
    pnr::RouteDesign::ActiveRouteRequest request(router, requester, false);
    constexpr size_t allowance = 2 * pnr::route_detail::full_search_states_per_hop;
    using Budget = pnr::route_detail::RouteReplacementBudget;
    constexpr size_t parent_allowance = 2 * pnr::route_detail::moving_trace_budget;
    const Budget enclosing(nested ? parent_allowance : 0);
    const auto before = work(Engine::preemption_replacement);
    const std::vector<RouteCutNode> expensive_cut{{cut_tile, CB_NODE_SRC, requested[1].jump}};
    require(!router.replacePreemptedRoutes(requester, expensive_cut, requested),
            "the expensive candidate replaced its owner");
    const auto spent = work(Engine::preemption_replacement) - before;
    require(spent == allowance, "the candidate spent " + std::to_string(spent) + " states");
    size_t unused = 0;
    if (nested)
        require(Budget::workLeft(unused) == parent_allowance - allowance,
                "the enclosing move did not keep its unused replacement states");
    expectPath(mesh.route(owner), original);

    const std::vector<RouteCutNode> alternate_cut{{alternate_hop.from, CB_NODE_SRC, alternate_hop.jump}};
    require(router.replacePreemptedRoutes(requester, alternate_cut, alternate_request),
            "the next candidate did not receive a fresh replacement allowance");
    auto replacement = alternate_path;
    replacement[3] = bypass;
    replacement[4] = bypass_exit;
    expectPath(mesh.route(alternate_owner), replacement);
    require(isRouteComplete(mesh.route(alternate_owner)), "the alternate owner lost its sink");
    require(!router.route_stage_failed && router.route_stats.preempt_success == 1 &&
            router.pending_route_todo.empty(), "the proof stopped the active request or scheduled work");
    require(!request.finish(false), "the replacement proof completed the requester");
    mesh.audit();
}
// Check that a costly endpoint proof preserves its owner and leaves the next candidate usable.
// Called by case850() with and without a larger enclosing replacement budget.

void case850()
{
    checkEndpointReplacementAllowance(false);
    checkEndpointReplacementAllowance(true);
}
// Exercise a standalone endpoint and the same proof nested inside a displaced output search.
// Called by runRoutingEngineRegression() for 8.50_moving_retries_occupied_endpoint_after_expensive_proof.

} // namespace routing_engines
