#include "ReplacementWork.h"
#include "RouteReplacementBudget.h"

namespace routing_engines
{

static void checkNestedReplacementLimit()
{
    using Budget = pnr::route_detail::RouteReplacementBudget;
    size_t unscoped = 100;
    const Budget parent(4000);
    {
        const Budget early(500, Budget::Limit::cap);
        const Budget candidate(4000);
        auto &remaining = Budget::workLeft(unscoped);
        require(remaining == 500, "the early proof inherited the full parent allowance");
        remaining -= 42;
    }
    require(Budget::workLeft(unscoped) == 3958, "the parent lost unused work or missed the early proof's charge");
}
// Verify a short replacement proof caps and charges an active parent allowance.
// Called by case512().

void case512()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    checkNestedReplacementLimit();
    Mesh mesh(16, 10);
    constexpr Coord incumbent_driver{3, 3}, retained{7, 3}, original_driver{12, 4};
    constexpr Coord contested_arrival{13, 4}, sink{13, 6}, incumbent_sink{12, 8};
    constexpr int retained_dst = 70;
    auto requester = connection(mesh, original_driver, sink);
    requester.to->outline.fixed = true;
    auto incumbent = connection(mesh, incumbent_driver, incumbent_sink);
    mesh.line({original_driver, contested_arrival, sink});
    Route original{mesh.pin(incumbent_driver, output_local, true),
                   mesh.jump(incumbent_driver, retained, output_local, anchor_node, 0, true),
                   mesh.jump(retained, original_driver, anchor_node, retained_dst),
                   mesh.jump(original_driver, contested_arrival, retained_dst),
                   mesh.jump(contested_arrival, incumbent_sink, anchor_node)};
    mesh.ground(original, incumbent_sink, anchor_node);

    addReplacementWork(mesh, original_driver, retained_dst, incumbent_sink);
    mesh.finalize();
    mesh.store(incumbent, original);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_preemption_enabled = router.fanout_preemption_enabled = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(requester.to);
    const auto before = work(Engine::preemption_replacement);
    const bool connected = router.reconnectPlacedConnection(
        requester, MovingForwardProbe::before_endpoint_relocation);
    const auto expanded = work(Engine::preemption_replacement) - before;
    require(!connected, "the occupied requester path was accepted");
    require(expanded == 2 * full_search_states_per_hop,
            "placed Trunk replacement expanded " + std::to_string(expanded) + " states");
    require(!router.route_stage_failed, "the placed proof reached the enclosing deadline");
    require(router.route_stats.preempt_success == 0 && router.pending_route_todo.empty(),
            "the router changed an owner or deferred the placed Trunk request");
    expectPath(mesh.route(incumbent), original);
    mesh.audit();
}
// Bound an occupied route proof during placed reconnection of a moved input.
// Called by runRoutingEngineRegression() for 5.12_placed_moving_reconnection_limits_replacement_work.
}
