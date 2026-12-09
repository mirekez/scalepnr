#include "Mesh.h"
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

static void addReplacementDeadEnds(Mesh &mesh, fpga::Coord retained_origin,
                                   int retained_dst, fpga::Coord incumbent_sink)
{
    using namespace fpga;
    constexpr Coord outside{4, 5}, return_tile{5, 6}, isolated_approach{9, 7};
    constexpr int lanes = 8, lane_dst = 80, bypass_dst = 75, isolated_arrival = 65;
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(retained_origin, {11, 5}, retained_dst, lane_dst + lane, lane);
        for (int x = 11; x > 6; --x)
            for (int previous = 0; previous < lanes; ++previous)
                mesh.jump({x, 5}, {x - 1, 5}, lane_dst + previous, lane_dst + lane, lane);
        mesh.jump({6, 5}, outside, lane_dst + lane);
    }
    mesh.jump(outside, return_tile, landing_node);
    mesh.jump(return_tile, incumbent_sink, landing_node, bypass_dst);
    mesh.arc(incumbent_sink, CB_NODE_DST, bypass_dst, CB_NODE_LOCAL, input_local);

    const auto isolated_jump = mesh.jump(isolated_approach, incumbent_sink, output_local,
                                         isolated_arrival, 0, true);
    mesh.arc(incumbent_sink, CB_NODE_DST, isolated_arrival, CB_NODE_LOCAL, input_local);
    for (int joint = 100; joint < 2500; ++joint)
        mesh.arc(isolated_approach, CB_NODE_JOINT, joint, CB_NODE_SRC, isolated_jump.jump);
}
// Add an out-of-bounds return and an isolated input approach to a replacement graph.
// Called by case512().
// The loops insert individual typed arcs at distinct Tiles and JOINTs.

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
                   mesh.jump(incumbent_driver, retained, output_local, landing_node, 0, true),
                   mesh.jump(retained, original_driver, landing_node, retained_dst),
                   mesh.jump(original_driver, contested_arrival, retained_dst),
                   mesh.jump(contested_arrival, incumbent_sink, landing_node)};
    mesh.ground(original, incumbent_sink, landing_node);

    addReplacementDeadEnds(mesh, original_driver, retained_dst, incumbent_sink);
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
