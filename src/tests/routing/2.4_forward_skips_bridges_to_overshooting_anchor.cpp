#include "Mesh.h"
#include "TraceRouteForward.h"

namespace routing_engines
{

// Exercise the production limit with the only available path just inside or outside it.
// Called by case24() at 22 and 23 Tiles past the target.
static void checkProductionOvershoot(int distance, bool reachable)
{
    using namespace fpga;
    Mesh mesh(30, 10);
    const Coord driver{4, 4}, sink{5, 4};
    auto task = connection(mesh, driver, sink);
    const auto expected = mesh.line({driver, {11, 4}, {17, 4}, {23, 4},
                                     {sink.x + distance, 4}, {23, 5}, {17, 5}, {11, 5}, sink});
    mesh.finalize();
    // Accept only the dedicated sink arrival at the end of the eight JUMPs.
    // Called from TraceRouteForward::visitAllFastForward().
    pnr::RouteEndpoints endpoint{[&](Tile &tile, int dst, bool, Route &terminal)
    {
        if (tile.coord != sink || dst != anchor_node)
            return false;
        terminal.assign(expected.end() - 2, expected.end());
        return true;
    }};
    Tile *mapped[] = {&mesh.tile(sink)};
    endpoint.terminal_tiles = mapped;
    pnr::TraceRouteForward trace;
    trace.docking = &endpoint;
    trace.engine = Engine::moving_destination;
    require(trace.overshoot.tiles == 22 && pnr::held_route_overshoot_tiles == 22,
            "ordinary and held routes must have a 22-Tile overshoot limit");
    require(trace.visitForward(&mesh.tile(driver), CB_NODE_LOCAL, output_local, sink) == reachable,
            "incorrect overshoot decision at " + std::to_string(distance) + " Tiles");
    if (reachable)
    {
        expectPath(trace.fragments, expected);
        trace.fragments.insert(trace.fragments.begin(), expected.front());
        mesh.store(task, std::move(trace.fragments));
    }
    mesh.audit();
}

// Check that alternate JOINT chains cannot keep an overshooting SRC ahead of a usable Takeoff.
// Called by runRoutingEngineRegression() for 2.4_forward_skips_bridges_to_overshooting_anchor.
// Each JOINT needs two directed arcs to the same SRC, which a single reachability mask cannot encode.
void case24()
{
    checkProductionOvershoot(22, true);
    checkProductionOvershoot(23, false);
    using namespace fpga;
    Mesh mesh(14, 10);
    const Coord source{4, 4}, sink{5, 4}, relay{4, 5}, beyond{11, 4};
    const auto task = connection(mesh, source, sink);
    constexpr int first_joint = 40, joint_count = 8, detour_joint = 70;
    const auto overshoot = mesh.jump(source, beyond, output_local, anchor_node, 1, true, first_joint);
    mesh.arc(beyond, CB_NODE_DST, overshoot.dst, CB_NODE_LOCAL, input_local);
    for (int joint = first_joint + 1; joint < first_joint + joint_count; ++joint)
    {
        mesh.arc(source, CB_NODE_LOCAL, output_local, CB_NODE_JOINT, joint);
        mesh.arc(source, CB_NODE_JOINT, joint, CB_NODE_SRC, overshoot.jump);
    }
    Route expected{mesh.pin(source, output_local, true),
                   mesh.jump(source, relay, output_local, anchor_node, 2, true, detour_joint),
                   mesh.jump(relay, sink, anchor_node, anchor_node, 2)};
    mesh.ground(expected, sink, anchor_node);
    mesh.finalize();

    // Accept the final JUMP only when it reaches the expected sink DST.
    // Called by TraceRouteForward::visitAllFastForward() in the five-Tile fixture.
    pnr::RouteEndpoints endpoint{[&](Tile &tile, int dst, bool, Route &terminal)
    {
        if (tile.coord != sink || dst != anchor_node)
            return false;
        terminal.assign(expected.end() - 2, expected.end());
        return true;
    }};
    Tile *mapped[] = {&mesh.tile(sink)};
    endpoint.terminal_tiles = mapped;
    pnr::TraceRouteForward trace;
    trace.docking = &endpoint;
    trace.engine = Engine::moving_destination;
    trace.overshoot.tiles = 5;
    require(trace.visitForward(&mesh.tile(source), CB_NODE_LOCAL, output_local, sink),
            "the overshooting SRC hid the next Takeoff");
    // The first two levels reach the relay. The next STEP can also cross the final JUMP.
    require(trace.edge_checks == 5,
            "expected two departure checks then three after deepening, got " + std::to_string(trace.edge_checks));
    expectPath(trace.fragments, expected);
    trace.fragments.insert(trace.fragments.begin(), expected.front());
    mesh.store(task, std::move(trace.fragments));
    mesh.audit();
}

} // namespace routing_engines
