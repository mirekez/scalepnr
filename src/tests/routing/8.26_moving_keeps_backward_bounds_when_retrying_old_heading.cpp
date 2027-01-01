#include "Mesh.h"
#include "MovingLimits.h"
#include "TraceRouteBackward.h"

namespace routing_engines
{

// Check old angle priority within the installed driver's physical corridor.
// Called by runRoutingEngineRegression() for 8.26_moving_keeps_backward_bounds_when_retrying_old_heading.
void case826()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{7, 4}, sink{6, 4}, old_heading{0, 4};
    const auto task = connection(mesh, source, sink);
    const auto excessive = mesh.line({source, {4, 4}, old_heading, sink});
    const auto expected = mesh.line({source, {7, 5}, {6, 5}, sink});
    mesh.finalize();

    // Accept the two Takeoff exits of the installed driver.
    // Called by visitBackwardTraceToTakeoff() while comparing the two corridors.
    const pnr::BackwardTakeoffProbe driver = [&](Tile &tile, int src,
                                                  pnr::BackwardTakeoffChoice &choice)
    {
        choice.local = output_local;
        return tile.coord == source && (src == expected[1].jump || src == excessive[1].jump);
    };
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    auto trace = runIsolatedMovingTrace(mesh.router, task.net_name, [&]
    {
        const pnr::BackwardTakeoffCancel stop = [&] { return mesh.router.routeStageSearchCancelled(); };
        return pnr::visitBackwardTraceToTakeoff(
            mesh.tile(sink), NodeMask{0, 1} << input_local, old_heading, index,
            driver, stop, nullptr, nullptr, 32768, {}, Engine::moving_trunk,
            {}, {}, {}, nullptr, {}, nullptr, {}, nullptr, source);
    });
    require(trace.success, "the backward trace could not reach the installed driver");
    expectPath(trace.fragments, expected);
    mesh.store(task, std::move(trace.fragments));
    mesh.audit();
}

} // namespace routing_engines
