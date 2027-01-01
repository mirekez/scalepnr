#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{

// Reject the out-of-bounds driver before committing the selected placement.
// Called by runRoutingEngineRegression() for 8.27_moving_rejects_out_of_bounds_driver_placement.
void case827()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord sink{2, 4}, illegal_driver{3, 4}, old_heading{9, 4}, legal_driver{2, 6};
    auto task = connection(mesh, legal_driver, sink);
    const auto excessive = mesh.line({illegal_driver, old_heading, sink});
    const auto expected = mesh.line({legal_driver, {2, 5}, sink});
    mesh.finalize();

    bool offered_illegal_driver = false;
    // Supply two valid placements whose traced suffixes have different physical bounds.
    // Called by visitBackwardTraceToTakeoff() at an eligible Takeoff.
    const auto place_driver = [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
    {
        choice.local = output_local;
        if (tile.coord == illegal_driver && src == excessive[1].jump)
        {
            offered_illegal_driver = true;
            return true;
        }

        return tile.coord == legal_driver && src == expected[1].jump;
    };
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    auto result = runIsolatedMovingTrace(mesh.router, task.net_name, [&]
    {
        const pnr::BackwardTakeoffCancel stop = [&] { return mesh.router.routeStageSearchCancelled(); };
        return pnr::visitBackwardTraceToTakeoff(
            mesh.tile(sink), NodeMask{0, 1} << input_local, old_heading, index,
            place_driver, stop, nullptr, nullptr, 2000, [&](Tile &tile)
            {
                return tile.coord == legal_driver || tile.coord == illegal_driver;
            }, Engine::moving_trunk);
    });
    require(result.success && !offered_illegal_driver,
            "Moving offered a driver whose traced route would fail the fixed JUMP bounds");
    expectPath(result.fragments, expected);
    mesh.store(task, std::move(result.fragments));
    mesh.audit();
}

} // namespace routing_engines
