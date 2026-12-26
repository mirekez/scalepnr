#include "Mesh.h"
#include "TraceRouteForward.h"

namespace routing_engines
{

// Check a shallow pass and its deeper retry on a one-JUMP route with two Landing paths.
// Called by case324() with the shortcut available or occupied.
static void checkLandingDepth(bool blocked)
{
    using namespace fpga;
    using namespace pnr;
    Mesh mesh;
    constexpr Coord source{4, 4}, sink{5, 4};
    const auto task = connection(mesh, source, sink);
    mesh.jump(source, sink, output_local, anchor_node, 0, true);
    mesh.arc(sink, CB_NODE_DST, anchor_node, CB_NODE_JOINT, 41);
    mesh.arc(sink, CB_NODE_JOINT, 41, CB_NODE_LOCAL, 42);
    mesh.arc(sink, CB_NODE_LOCAL, 42, CB_NODE_JOINT, 43);
    mesh.arc(sink, CB_NODE_JOINT, 43, CB_NODE_JOINT, 44);
    mesh.arc(sink, CB_NODE_DST, anchor_node, CB_NODE_JOINT, 45);
    mesh.arc(sink, CB_NODE_JOINT, 45, CB_NODE_JOINT, 44);
    mesh.arc(sink, CB_NODE_JOINT, 44, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    LocalSearchDepth remaining;
    RouteEndpoints endpoints;
    endpoints.sink_depth = &remaining;
    endpoints.sink = [&](Tile &tile, int dst, bool, Route &terminal)
    {
        if (tile.coord != sink || dst != anchor_node)
            return false;
        return searchMappedPin(tile, input_local, LocalSearchDirection::input,
            [&](const LocalSearchNode &node)
            {
                if (node.type == CB_NODE_DST)
                    return node.node == dst;
                return !blocked || node.type != CB_NODE_JOINT || node.node != 45;
            },
            [&](const LocalNodePath &path)
            {
                RouteEndpoints::appendLocalEndpointEdges(path, LocalSearchDirection::input, terminal);
                terminal.push_back(mesh.pin(sink, input_local, false));
                return SearchStep::done;
            }, remaining);
    };
    // Use the same depth passed to Moving when the Forward trace reaches the sink.
    // Called by RouteEndpoints::appendTerminal() for each eligible DST.
    const size_t needed = blocked ? 5 : 3;
    TraceRouteForward trace;
    trace.docking = &endpoints;
    trace.max_hops = needed - 1;
    require(!trace.run(&mesh.tile(source), CB_NODE_LOCAL, output_local, sink),
            "Landing spent depth already used by the JUMP");
    require(trace.fragments.empty(), "depth rejection retained fragments");
    trace.max_hops = needed;
    require(trace.run(&mesh.tile(source), CB_NODE_LOCAL, output_local, sink),
            "a depth cutoff prevented the deeper retry");
    require(route_detail::routeSearchDepth(trace.fragments) == needed,
            "the retry did not use the shortest available Landing");
    trace.fragments.insert(trace.fragments.begin(), mesh.pin(source, output_local, true));
    mesh.store(task, std::move(trace.fragments));
    mesh.audit();
}

// Spend a single reverse depth allowance on a compact Landing, JUMP and Takeoff.
// Called by case324() to ensure the same intermediate nodes count in either direction.
static void checkReverseDepth()
{
    using namespace fpga;
    using namespace pnr;
    Mesh mesh;
    constexpr Coord source{4, 4}, sink{5, 4};
    const auto task = connection(mesh, source, sink);
    const auto departure = mesh.jump(source, sink, output_local, anchor_node, 0, true, 41);
    Route landing;
    mesh.ground(landing, sink, anchor_node, input_local, 42);
    mesh.finalize();
    auto index = buildBackwardResolveIndex(mesh.device, sink, 8);
    const auto attempt = [&](size_t limit)
    {
        return traceBackwardToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
            source, index, [&](Tile &tile, int src, BackwardTakeoffChoice &choice)
            {
                choice.local = output_local;
                choice.joint = 41;
                return tile.coord == source && src == departure.jump;
            }, {}, nullptr, nullptr, 256, {}, Engine::moving_trunk, {}, {}, {}, nullptr,
            {}, nullptr, {}, nullptr, std::nullopt, {}, 256, limit);
    };
    // Offer the required Takeoff on the only physical connection.
    // Called twice by checkReverseDepth() with different maximum depths.
    require(!attempt(2).success, "reverse Takeoff ignored the Landing JOINT");
    auto result = attempt(3);
    require(result.success && route_detail::routeSearchDepth(result.fragments) == 3,
            "reverse trace failed to count the two compact JOINTs and JUMP exactly once");
    result.fragments.insert(result.fragments.begin(), mesh.pin(source, output_local, true));
    mesh.store(task, std::move(result.fragments));
    mesh.audit();
}

// Verify shortest-first routing and the deeper alternative with the same local topology.
// Called by runRoutingEngineRegression() for 3.24_local_search_shares_step_depth.
void case324()
{
    checkLandingDepth(false);
    checkLandingDepth(true);
    checkReverseDepth();
}

} // namespace routing_engines
