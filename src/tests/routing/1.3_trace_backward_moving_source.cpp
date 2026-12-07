#include "Mesh.h"
#include "TraceRouteBackward.h"

namespace routing_engines
{

static void checkOvershootLeavesPossibleDriver()
{
    using namespace fpga;
    Mesh mesh(18, 10);
    constexpr Coord sink{8, 4}, east{15, 4}, west{2, 4}, driver{13, 4};
    constexpr int east_arrival = 62, return_arrival = 63;
    const auto task = connection(mesh, driver, sink);
    mesh.jump(east, sink, east_arrival, landing_node, 1);
    mesh.jump(sink, east, return_arrival, east_arrival, 1);
    mesh.jump(west, sink, output_local, return_arrival, 1, true);
    const auto expected = mesh.line({driver, {8, 5}, sink});
    mesh.finalize();

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 18);
    bool tried_west = false;
    auto result = pnr::traceBackwardToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
        east, index, [&](Tile &tile, int, pnr::BackwardTakeoffChoice &takeoff)
        {
            tried_west |= tile.coord == west;
            takeoff.local = output_local;
            return tile.coord == driver || tile.coord == west;
        }, {}, nullptr, nullptr, 128,
        [&](Tile &tile) { return tile.coord == driver || tile.coord == west; },
        pnr::RouteSearchEngine::moving_trunk);
    require(result.success && result.source_tile == &mesh.tile(driver) && !tried_west,
            "the reverse placement trace followed a detour that excludes every possible driver");
    result.fragments.insert(result.fragments.begin(), expected.front());
    expectPath(result.fragments, expected);
    mesh.store(task, std::move(result.fragments));
    mesh.audit();
}
// Prune a reverse detour once its opposing JUMPs exclude every driver coordinate.
// Called by case13() alongside the production Moving Trunks regression.

// Route the exact reached SRC from the new driver's mapped output LOCAL.
// Used by 1.3_trace_backward_moving_source.
void case13()
{
    checkOvershootLeavesPossibleDriver();
    Mesh m;
    const Coord old{0, 5}, moved{3, 5}, sink{9, 5};
    auto &driver = m.cell(old, "driver", {{"O", true}}, true);
    auto &load = m.cell(sink, "sink", {{"I0", false}});
    auto &net = m.net(driver, "O", load, "I0", "moved_driver");
    auto task = m.task(net, driver, load);
    m.packable(moved);
    Route proposed{m.pin(moved, output_local, true),
                   m.jump(moved, {6, 5}, output_local, landing_node, 0, true, 310),
                   m.jump({6, 5}, sink, landing_node)};
    m.ground(proposed, sink, landing_node);
    m.finalize();
    std::string reason;
    const bool completed = m.router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(completed, reason);
    require(driver.coord == moved && load.coord == sink, "Moving Trunks chose the wrong placement");
    expectPath(m.route(task), proposed);
    require(m.route(task)[1].joint == 310, "driver did not use the proposed output JOINT");
    m.audit();
}

} // namespace routing_engines
