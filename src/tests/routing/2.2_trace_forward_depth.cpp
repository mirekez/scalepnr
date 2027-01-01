#include "Mesh.h"
#include "TraceRouteForward.h"

namespace routing_engines
{

// Check that each bridged relay inherits the depth limit of the current root pass.
// Called by case22Depth() before the long detour.
// Each physical relay needs a separate JUMP and JOINT in its own Crossbar.
static void checkBridgedSteps()
{
    using namespace fpga;
    Mesh mesh(12, 3);
    const Coord source{1, 1}, sink{10, 1};
    const auto task = connection(mesh, source, sink);
    Route expected{mesh.pin(source, output_local, true)};
    expected.push_back(mesh.jump(source, {2, 1}, output_local, anchor_node, 0, true));
    for (int x = 2; x < sink.x; ++x)
        expected.push_back(mesh.jump({x, 1}, {x + 1, 1}, anchor_node, anchor_node, 0, false, 9));
    mesh.ground(expected, sink, anchor_node);
    mesh.finalize();

    // Ground only the last arrival of the nine-JUMP chain.
    // Called by the forward trace at each candidate endpoint.
    pnr::RouteEndpoints endpoint{[&](Tile &tile, int dst, bool, Route &terminal)
    {
        if (tile.coord != sink || dst != anchor_node)
            return false;
        terminal.assign(expected.end() - 2, expected.end());
        return true;
    }};
    pnr::TraceRouteForward trace;
    trace.docking = &endpoint;
    // STEP 14 visits the root and seven arrivals. STEP 28 visits the root and all nine.
    trace.max_expansions = 8 + 10;
    require(trace.visitForward(&mesh.tile(source), CB_NODE_LOCAL, output_local, sink) &&
                trace.expansions_used == 18 && trace.edge_checks == 16,
            "a JOINT restarted depth passes inside the forward chain");
    expectPath(trace.fragments, expected);
    trace.fragments.insert(trace.fragments.begin(), expected.front());
    mesh.store(task, std::move(trace.fragments));
    mesh.audit();
}

// Bound forward bridge work and check that direct exits precede the long detour.
// Called by runRoutingEngineRegression() for 2.2_trace_forward_depth.
// Install each successive Tile jump explicitly so the long branch has a single continuation.
void case22Depth()
{
    checkBridgedSteps();
    using namespace fpga;
    constexpr int height = 260;
    Mesh mesh(2, height);
    const Coord source{0, 0}, sink{1, 0}, turn{0, height - 1};
    const auto task = connection(mesh, source, sink);
    Route expected = mesh.line({source, sink});
    constexpr int first_joint = 50, relay_local = 51, second_joint = 52;
    const auto departure = mesh.jump(source, {0, 1}, output_local, anchor_node, 1, true);
    mesh.tile(source).cb_type->local_src[output_local].nodes.clearBit(departure.jump);
    mesh.arc(source, CB_NODE_LOCAL, output_local, CB_NODE_JOINT, first_joint);
    mesh.arc(source, CB_NODE_JOINT, first_joint, CB_NODE_LOCAL, relay_local);
    mesh.arc(source, CB_NODE_LOCAL, relay_local, CB_NODE_JOINT, second_joint);
    mesh.arc(source, CB_NODE_JOINT, second_joint, CB_NODE_SRC, departure.jump);
    for (int y = 1; y < height - 1; ++y)
        mesh.jump({0, y}, {0, y + 1}, anchor_node, anchor_node, 1);
    mesh.jump(turn, {1, turn.y}, anchor_node, anchor_node, 1);
    for (int y = height - 1; y > 0; --y)
        mesh.jump({1, y}, {1, y - 1}, anchor_node, anchor_node, 1);
    mesh.finalize();

    pnr::RouteEndpoints docking;
    // Ground only the exact mapped input at the end of either branch.
    // Called by landing_detail::appendReachedLanding() during the forward trace.
    docking.sink = [&](Tile &tile, int dst, bool, Route &input)
    {
        if (tile.coord != sink || dst != anchor_node)
            return false;
        input.assign(expected.end() - 2, expected.end());
        return true;
    };
    pnr::TraceRouteForward trace;
    trace.docking = &docking;
    require(trace.visitForward(&mesh.tile(source), CB_NODE_LOCAL, output_local, turn, 0),
            "forward trace did not try the later root exit within the first depth pass");
    const size_t initial_limit = 3 * (height - 1) / 2 + 1;
    require(trace.expanded == 2,
            "the trace tried an internal chain before its direct jump");
    expectPath(trace.fragments, expected);

    pnr::TraceRouteForward detour;
    detour.docking = &docking;
    detour.root_exclusions.setBit(expected[1].jump);
    detour.max_expansions = initial_limit + 1;
    require(!detour.visitForward(&mesh.tile(source), CB_NODE_LOCAL, output_local, turn, 0) &&
            detour.budget_exhausted && detour.expansions_used == initial_limit + 1,
            "the next depth pass received a fresh state allowance");

    detour.max_expansions = 1000;
    require(detour.visitForward(&mesh.tile(source), CB_NODE_LOCAL, output_local, turn, 0) &&
            detour.expanded > initial_limit + 500,
            "the second depth pass did not finish the long branch");
    require(detour.fragments.size() > 512,
            "the previous fixed depth limit still restricted the long branch");
    require(std::ranges::any_of(detour.fragments, [&](const Wire &fragment)
    {
        return fragment.type == Wire::WIRE_ROUTE_EDGE && fragment.from == source &&
               fragment.from_node_type == CB_NODE_LOCAL && fragment.from_node == relay_local &&
               fragment.to_node_type == CB_NODE_JOINT && fragment.to_node == second_joint;
    }), "the long branch omitted a relay in its recorded path");

    trace.fragments.insert(trace.fragments.begin(), expected.front());
    mesh.store(task, std::move(trace.fragments));
    mesh.audit();
}

} // namespace routing_engines
