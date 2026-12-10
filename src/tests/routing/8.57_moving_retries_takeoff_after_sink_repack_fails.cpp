#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case857()
{
    Mesh mesh(16, 10);
    constexpr Coord incumbent_driver{3, 3}, incumbent_relay{7, 3}, original_driver{12, 4};
    constexpr Coord contested_arrival{13, 4}, sink{13, 6}, incumbent_sink{12, 8};
    constexpr Coord relocated_driver{12, 6};
    constexpr int retained_dst = 70;
    auto requester = connection(mesh, original_driver, sink);
    requester.to->outline.fixed = true;
    auto incumbent = connection(mesh, incumbent_driver, incumbent_sink);
    mesh.line({original_driver, contested_arrival, sink});
    Route original{mesh.pin(incumbent_driver, output_local, true),
                   mesh.jump(incumbent_driver, incumbent_relay, output_local, landing_node, 0, true),
                   mesh.jump(incumbent_relay, original_driver, landing_node, retained_dst),
                   mesh.jump(original_driver, contested_arrival, retained_dst),
                   mesh.jump(contested_arrival, incumbent_sink, landing_node)};
    mesh.ground(original, incumbent_sink, landing_node);
    mesh.packable(relocated_driver);
    const auto alternate = mesh.line({relocated_driver, sink});
    mesh.finalize();
    mesh.store(incumbent, original);

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
    std::string reason;
    const bool routed = router.routeWithDriverMoving(requester, nullptr, &reason);
    require(routed, reason);
    require(std::ranges::any_of(router.failure_decisions, [&](const auto &event)
    {
        return event.contains("TRUNK_LEASE_REJECT phase=replacement_proof ") &&
               event.contains(requester.net_name) && event.contains("occupied_takeoff=true");
    }), "Moving did not reject the occupied Takeoff during replacement proof");
    require(requester.from->coord == relocated_driver && requester.to->coord == sink,
            "Moving failed to use the free driver site at the original sink");
    expectPath(mesh.route(requester), alternate);
    expectPath(mesh.route(incumbent), original);
    require(router.route_stats.preempt_success == 0 && router.pending_route_todo.empty(),
            "Moving changed the incumbent or deferred work");
    mesh.audit();
}
// Exercise driver relocation after an in-place Takeoff is refused and the sink cannot repack.
// Called by runRoutingEngineRegression() for 8.57_moving_retries_takeoff_after_sink_repack_fails.

} // namespace routing_engines
