#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{

static void checkPlacedDriverBeforeDeepTrace(bool free_takeoff)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(22, 10);
    constexpr Coord driver{18, 4}, branch{19, 6}, sink{3, 4};
    auto task = connection(mesh, driver, sink);
    const auto detour = mesh.line({driver, branch, {14, 6}, {10, 6}, {6, 6}, {5, 5}, sink});
    const Route prefix{detour[0], detour[1]};
    const auto direct = mesh.line({driver, {13, 4}, {8, 4}, sink}, output_local, input_local, 1);
    const auto incumbent = free_takeoff ? std::nullopt
                                       : std::optional{occupyJump(mesh, direct[1])};
    mesh.finalize();
    mesh.store(task, prefix);
    mesh.tile(branch).cb.dst_busy.nodes.setBit(landing_node);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(task.to);
    require(tracePlacedMovingFixture(router, task, true, MovingForwardProbe::before_endpoint_relocation),
            "the held input could not reach its placed driver");
    const auto &path = mesh.route(task);
    if (free_takeoff)
        require(path.size() == direct.size(), "the deep retained detour won before the placed Takeoff");
    expectPath(path, free_takeoff ? direct : detour);
    if (incumbent)
        expectPath(mesh.route(incumbent->task), incumbent->original);
    require(task.from->coord == driver && task.to->coord == sink,
            "the placed Takeoff changed an endpoint");
    mesh.audit();
}
// Prefer the short fixed-driver route when a held input's partial prefix needs a longer detour.
// Called by case874() for a free Takeoff and an occupied Takeoff.

void case874()
{
    checkPlacedDriverBeforeDeepTrace(true);
    checkPlacedDriverBeforeDeepTrace(false);
}
// Check the placed Takeoff first and preserve the retained route when the Takeoff is occupied.
// Called by runRoutingEngineRegression() for 8.74_moving_checks_placed_driver_before_deep_retained_trace.

} // namespace routing_engines
