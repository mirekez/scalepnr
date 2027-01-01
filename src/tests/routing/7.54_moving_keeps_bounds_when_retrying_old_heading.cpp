#include "Mesh.h"
#include "TraceRouteForward.h"

namespace routing_engines
{

// Exercise an old-heading retry against the corridor of the placed sink.
// Called by runRoutingEngineRegression() for 7.54_moving_keeps_bounds_when_retrying_old_heading.
void case754()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{2, 4}, sink{3, 4}, old_heading{9, 4};
    const auto task = connection(mesh, source, sink);
    constexpr int overshoot_arrival = 41;
    mesh.jump(source, old_heading, output_local, overshoot_arrival, 0, true);
    mesh.jump(old_heading, {5, 4}, overshoot_arrival, overshoot_arrival);
    mesh.jump({5, 4}, sink, overshoot_arrival, overshoot_arrival);
    Route overshoot_terminal;
    mesh.ground(overshoot_terminal, sink, overshoot_arrival);
    const auto expected = mesh.line({source, {2, 5}, {2, 6}, sink});
    mesh.finalize();

    pnr::RouteEndpoints endpoint{[&](Tile &tile, int dst, bool, Route &terminal)
    {
        if (tile.coord != sink || (dst != anchor_node && dst != overshoot_arrival))
            return false;
        if (dst == overshoot_arrival)
            terminal = overshoot_terminal;
        else
            terminal.assign(expected.end() - 2, expected.end());
        return true;
    }};
    Tile *mapped[] = {&mesh.tile(sink)};
    endpoint.terminal_tiles = mapped;
    pnr::TraceRouteForward trace;
    trace.docking = &endpoint;
    trace.engine = Engine::moving_destination;
    require(trace.visitForward(&mesh.tile(source), CB_NODE_LOCAL, output_local, old_heading),
            "the old heading hid the legal route to the new sink");
    trace.fragments.insert(trace.fragments.begin(), expected.front());
    expectPath(trace.fragments, expected);
    mesh.store(task, std::move(trace.fragments));
    mesh.audit();
}

} // namespace routing_engines
