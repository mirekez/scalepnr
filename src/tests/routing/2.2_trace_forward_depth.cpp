#include "Mesh.h"
#include "TraceRouteForward.h"

namespace routing_engines
{

void case22Depth()
{
    using namespace fpga;
    constexpr int height = 260;
    Mesh mesh(2, height);
    const Coord source{0, 0}, sink{1, 0}, turn{0, height - 1};
    const auto task = connection(mesh, source, sink);
    Route expected = mesh.line({source, sink});
    mesh.jump(source, {0, 1}, output_local, landing_node, 1, true);
    for (int y = 1; y < height - 1; ++y)
        mesh.jump({0, y}, {0, y + 1}, landing_node, landing_node, 1);
    mesh.jump(turn, {1, turn.y}, landing_node, landing_node, 1);
    for (int y = height - 1; y > 0; --y)
        mesh.jump({1, y}, {1, y - 1}, landing_node, landing_node, 1);
    mesh.finalize();

    pnr::Docking docking;
    docking.sink = [&](Tile &tile, int dst, bool, Route &input)
    {
        if (tile.coord != sink || dst != landing_node)
            return false;
        input.assign(expected.end() - 2, expected.end());
        return true;
    };
    // Ground only the exact mapped input at the end of either branch.
    // Called by Docking::appendTerminal() during the forward trace.
    pnr::TraceRouteForward trace;
    trace.docking = &docking;
    require(trace.run(&mesh.tile(source), CB_NODE_LOCAL, output_local, turn, 0),
            "forward depth guard stopped the later root exit");
    require(trace.expanded > 500, "the trace did not visit the long branch");
    expectPath(trace.fragments, expected);

    trace.fragments.insert(trace.fragments.begin(), expected.front());
    mesh.store(task, std::move(trace.fragments));
    mesh.audit();
}
// Backtrack from a deep angle-preferred branch and complete Grounding from a later exit.
// Called by runRoutingEngineRegression() for 2.2_trace_forward_depth.
// Install each successive Tile jump explicitly so the long branch has a single continuation.

} // namespace routing_engines
