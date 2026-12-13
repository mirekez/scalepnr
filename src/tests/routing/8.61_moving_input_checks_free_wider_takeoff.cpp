#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{

void case861()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(16, 12);
    constexpr Coord driver{8, 3}, sink{8, 5};
    auto task = connection(mesh, driver, sink);
    task.from->outline.fixed = task.to->outline.fixed = true;
    const auto narrow = mesh.line({driver, {8, 4}, sink});
    const auto detour = mesh.line({driver, {2, 3}, {7, 4}, sink}, output_local, input_local, 1);
    const auto incumbent = occupyJump(mesh, narrow[1]);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(task.to);
    const auto before = work(Engine::preemption_replacement);
    const bool connected = runIsolatedMovingTrace(router, task.net_name, [&]
    {
        return router.reconnectPlacedConnection(task, MovingForwardProbe::before_endpoint_relocation);
    });
    require(connected, "the placed input did not reach the free three-JUMP route");
    require(work(Engine::preemption_replacement) == before && router.route_stats.preempt_success == 0,
            "the placed input tried to replace an incumbent before the free detour");
    expectPath(mesh.route(task), detour);
    expectPath(mesh.route(incumbent.task), incumbent.original);
    require(task.from->coord == driver && task.to->coord == sink && router.pending_route_todo.empty(),
            "the placed input moved an endpoint or deferred a connection");
    mesh.audit();
}
// Reconnect a moved input through a free wider route before attempting an occupied Takeoff.
// Called by runRoutingEngineRegression() for 8.61_moving_input_checks_free_wider_takeoff.

} // namespace routing_engines
