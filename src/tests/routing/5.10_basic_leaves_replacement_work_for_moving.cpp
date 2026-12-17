#include "ReplacementWork.h"

namespace routing_engines
{

void case510()
{
    using namespace fpga;
    Mesh mesh(16, 10);
    constexpr Coord incumbent_driver{3, 3}, retained{7, 3}, original_driver{12, 4};
    constexpr Coord contested_arrival{13, 4}, sink{13, 6}, incumbent_sink{12, 8};
    constexpr Coord relocated_driver{12, 6};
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
    mesh.packable(relocated_driver);
    const auto alternate = mesh.line({relocated_driver, sink});
    mesh.finalize();
    mesh.store(incumbent, original);

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::BASIC_STAGE_INDEX;
    const auto before = work(Engine::preemption_replacement);
    require(router.routeTaskOrFail(requester, "Basic routing", 80, false, false, true),
            "Basic and Moving failed to complete the connection");
    const auto expanded = work(Engine::preemption_replacement) - before;
    constexpr size_t allowance = 2 * pnr::route_detail::full_search_states_per_hop;
    require(expanded > allowance && expanded <= 3 * allowance,
            "Basic and Moving used " + std::to_string(expanded) + " replacement states");
    require(requester.from->coord == relocated_driver && requester.to->coord == sink,
            "Moving did not find the free driver placement");
    expectPath(mesh.route(requester), alternate);
    expectPath(mesh.route(incumbent), original);
    require(router.route_stats.preempt_success == 0 && router.pending_route_todo.empty(),
            "Moving changed the incumbent or deferred work");
    mesh.audit();
}
// Check that Basic limits rejected replacement work and completes via Moving.
// Called by runRoutingEngineRegression() for 5.10_basic_leaves_replacement_work_for_moving.

} // namespace routing_engines
