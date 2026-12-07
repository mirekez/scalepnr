#include "Mesh.h"
#include "TraceRouteForward.h"

namespace routing_engines
{

void case749()
{
    using namespace fpga;
    Mesh mesh(18, 10);
    const Coord source{8, 4}, east{15, 4}, west{2, 4}, sink{13, 4};
    constexpr int return_dst = 63;
    const auto task = connection(mesh, source, sink);
    mesh.jump(source, east, output_local, landing_node, 1, true);
    mesh.jump(east, source, landing_node, return_dst, 1);
    const auto westward = mesh.jump(source, west, return_dst, landing_node, 1);
    mesh.arc(west, CB_NODE_DST, landing_node, CB_NODE_LOCAL, 180);
    const auto expected = mesh.line({source, {8, 5}, sink});
    mesh.finalize();
    const auto landings = mesh.device.resolveJumpTargets(mesh.tile(source), westward.jump);
    require(landings.size() == 1 && landings.front().tile == &mesh.tile(west),
            "the fixture's conflicting JUMP has no physical landing");

    pnr::RouteEndpoints endpoint{[&](Tile &tile, int dst, bool, Route &terminal)
    {
        if (tile.coord != sink || dst != landing_node)
            return false;
        terminal.assign(expected.end() - 2, expected.end());
        return true;
    }};
    endpoint.placement_allowed = [&](Tile &tile) { return tile.coord == sink; };
    pnr::TraceRouteForward trace;
    trace.docking = &endpoint;
    trace.engine = Engine::moving_destination;
    require(trace.run(&mesh.tile(source), CB_NODE_LOCAL, output_local, sink),
            "the placement trace lost its other branch after pruning an empty destination range");
    require(trace.expanded == 5 && trace.edge_checks == 5,
            "the trace entered a Tile after its JUMPs excluded every possible sink");
    expectPath(trace.fragments, expected);
    trace.fragments.insert(trace.fragments.begin(), expected.front());
    mesh.store(task, std::move(trace.fragments));
    mesh.audit();
}
// Prune a branch as soon as the east and west JUMPs leave no possible sink coordinate.
// Called by runRoutingEngineRegression() for 7.49_moving_prunes_paths_without_a_possible_sink.

} // namespace routing_engines
