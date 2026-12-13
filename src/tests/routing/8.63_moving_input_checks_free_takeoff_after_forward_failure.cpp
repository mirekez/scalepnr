#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{

void case863()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(16, 12);
    constexpr Coord driver{8, 3}, sink{8, 5};
    auto task = connection(mesh, driver, sink);
    task.from->outline.fixed = task.to->outline.fixed = true;
    const auto detour = mesh.line({driver, {2, 3}, {7, 4}, sink}, output_local, input_local, 1);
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
    require(connected, "the moved input missed its free detour after the Forward trace failed");
    expectPath(mesh.route(task), detour);
    require(task.from->coord == driver && task.to->coord == sink &&
                work(Engine::preemption_replacement) == before && router.pending_route_todo.empty(),
            "the placed retry changed an endpoint or attempted a replacement");
    mesh.audit();
}
// Check a bounded free Takeoff for a nearby held input with no occupied approach.
// Called by runRoutingEngineRegression() for 8.63_moving_input_checks_free_takeoff_after_forward_failure.

} // namespace routing_engines
