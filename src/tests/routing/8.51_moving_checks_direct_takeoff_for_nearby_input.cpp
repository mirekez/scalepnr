#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{

void case851()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord driver{3, 3}, retained{3, 4}, relay{4, 4}, sink{3, 5};
    auto task = connection(mesh, driver, sink);
    const auto detour = mesh.line({driver, retained, relay, sink});
    const Route prefix{detour.begin(), detour.begin() + 2};
    const auto direct = mesh.line({driver, sink}, output_local, input_local, 1);
    mesh.finalize();
    mesh.store(task, prefix);
    mesh.tile(retained).cb.dst_busy.nodes.setBit(landing_node);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(task.to);
    require(tracePlacedMovingFixture(router, task, true, MovingForwardProbe::before_endpoint_relocation),
            "the placed driver could not reconnect the moved input");
    expectPath(mesh.route(task), direct);
    require(task.from->coord == driver && task.to->coord == sink,
            "the placed reconnection changed either endpoint");
    mesh.audit();
}
// Route a moved input directly when its retained prefix needs a longer continuation.
// Called by runRoutingEngineRegression() for 8.51_moving_checks_direct_takeoff_for_nearby_input.

} // namespace routing_engines
