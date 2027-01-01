#include "Mesh.h"
#include "RouteSearchBudget.h"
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
    // Use the same depth passed to Moving when the Forward trace reaches the sink.
    // Called by landing_detail::appendReachedLanding() for each eligible DST.
    endpoints.sink = [&](Tile &tile, int dst, bool, Route &terminal)
    {
        if (tile.coord != sink || dst != anchor_node)
            return false;
        return visitAllMappedPinPaths(tile, input_local, LocalSearchDirection::input,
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
    const size_t needed = blocked ? 5 : 3;
    TraceRouteForward trace;
    trace.docking = &endpoints;
    trace.max_hops = needed - 1;
    require(!trace.visitForward(&mesh.tile(source), CB_NODE_LOCAL, output_local, sink),
            "Landing spent depth already used by the JUMP");
    require(trace.fragments.empty(), "depth rejection retained fragments");
    trace.max_hops = needed;
    require(trace.visitForward(&mesh.tile(source), CB_NODE_LOCAL, output_local, sink),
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
    // Offer the required Takeoff on the only physical connection.
    // Called twice by checkReverseDepth() with different maximum depths.
    const auto attempt = [&](size_t limit)
    {
        return visitBackwardTraceToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
            source, index, [&](Tile &tile, int src, BackwardTakeoffChoice &choice)
            {
                choice.local = output_local;
                choice.joint = 41;
                return tile.coord == source && src == departure.jump;
            }, {}, nullptr, nullptr, 256, {}, Engine::moving_trunk, {}, {}, {}, nullptr,
            {}, nullptr, {}, nullptr, std::nullopt, {}, 256, limit);
    };
    require(!attempt(2).success, "reverse Takeoff ignored the Landing JOINT");
    auto result = attempt(3);
    require(result.success && route_detail::routeSearchDepth(result.fragments) == 3,
            "reverse trace failed to count the two compact JOINTs and JUMP exactly once");
    result.fragments.insert(result.fragments.begin(), mesh.pin(source, output_local, true));
    mesh.store(task, std::move(result.fragments));
    mesh.audit();
}

// Reach one shared LOCAL through two prefixes and check the typed relay leases.
// Called by case324() below, at and above the shortest Takeoff depth.
static void checkLocalTakeoff(size_t limit, bool cancel = false)
{
    using namespace fpga;
    using namespace pnr;
    Tile tile{};
    CBType cb;
    tile.cb_type = &cb;
    constexpr int src = 16, dst = 32, relay_src = 12;
    cb.local_src[1].nodes.setBit(src);
    cb.local_src[9].nodes.setBit(src);
    cb.local_local[2].nodes.setBit(1);
    cb.local_local[3].nodes.setBit(2);
    cb.local_local[3].nodes.setBit(9);
    cb.joint_local[4].nodes.setBit(3);
    cb.src_joint[relay_src].nodes.setBit(4);
    cb.local_src[5].nodes.setBit(relay_src);
    cb.dst_local[dst].nodes.setBit(5);
    cb.dst_local[dst + 1].nodes.setBit(5);
    const auto reverse = cb.buildBackwardMasks();
    RouteSearchBudget budget{"localBackwardSearch", 32};
    int calls = 0;
    bool cutoff = false;
    // Verify the relay types while the actual Takeoff chain is leased.
    // Called by visitAllLocalBackward() when the DST can be reached within STEP.
    const auto verify = [&](int reached, const CrossbarPath *path)
    {
        ++calls;
        require(calls == 1, "cancelled Takeoff offered a second DST");
        require(reached == dst && path && path->depth == limit, "wrong Takeoff depth or DST");
        return withTransitLeases(tile.cb, path, [&]
        {
            require(tile.cb.src_busy.nodes.testBit(relay_src) && tile.cb.joint_busy.nodes.testBit(4) &&
                    !tile.cb.joint_busy.nodes.testBit(relay_src), "intermediate SRC leased a JOINT");
            return !cancel;
        });
    };
    const bool found = visitAllLocalBackward(TakeoffViaLocal{tile, src, tile.cb, reverse, {}, {}, budget,
        [&] { return cancel && calls != 0; }, [](int) {}, verify, {limit, &cutoff}});
    require(limit < 5 ? !found && cutoff && !calls : found == !cancel && calls == 1,
            "the long approach prevented a shorter LOCAL Takeoff");
    require(tile.cb.src_busy.nodes == NodeMask{} && tile.cb.joint_busy.nodes == NodeMask{} &&
            tile.cb.local_busy.nodes == NodeMask{}, "Takeoff left relay leases behind");
}

// A bounded pin walk must resume at the direct LOCAL arc after a longer path runs out of STEP.
// Called by case324() in both directions.
static void checkPinShortcut(bool backward)
{
    using namespace fpga;
    using namespace pnr;
    CBType cb;
    Tile tile{};
    tile.cb_type = &cb;
    cb.local_local[0].nodes.setBit(1);
    cb.local_joint[1].nodes.setBit(2);
    cb.joint_joint[2].nodes.setBit(3);
    cb.joint_local[3].nodes.setBit(4);
    cb.local_local[1].nodes.setBit(4);
    cb.local_local[4].nodes.setBit(5);
    bool cutoff = false;
    // Accept only the far pin reached through the shortcut.
    // Called by both directions of the local pin walk.
    const auto enter = [&](const LocalNodePath &path)
    {
        if (path.node.type != CB_NODE_LOCAL || path.node.node != (backward ? 0 : 5))
            return SearchStep::expand;
        require(path.size == 4, "pin shortcut retained the two-JOINT detour");
        return SearchStep::done;
    };
    const LocalPathSearch search{.enter = enter,
        .available = [](const LocalNodePath &, const LocalSearchNode &) { return true; },
        .exhausted = [](const LocalNodePath &) {}, .depth = {4, &cutoff}};
    const LocalNodePath root{{&tile, CB_NODE_LOCAL, backward ? 5 : 0}, nullptr};
    const LocalPinWalk walk{search, root};
    const bool reached = backward ? visitAllLocalBackward(walk) : visitAllLocalForward(walk);
    require(cutoff && reached, "a depth-limited JOINT detour hid the direct LOCAL arc");
}

// Find the three-LOCAL shortcut when the first path spends an extra JOINT.
// Called by case324() for the typed reverse Landing and linked forward trace.
// The failing and succeeding limits require separate traces with their own leases.
static void checkLinkedShortcut()
{
    using namespace fpga;
    using namespace pnr;
    Mesh mesh;
    constexpr Coord start{3, 3}, remote{4, 3};
    constexpr int first = 150, middle = 151, last = 152;
    auto &tile = mesh.tile(start);
    auto &sink = mesh.tile(remote);
    mesh.arc(start, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, first);
    mesh.arc(start, CB_NODE_LOCAL, first, CB_NODE_LOCAL, middle);
    mesh.arc(start, CB_NODE_LOCAL, middle, CB_NODE_JOINT, 22);
    mesh.arc(start, CB_NODE_JOINT, 22, CB_NODE_LOCAL, last);
    mesh.arc(start, CB_NODE_LOCAL, middle, CB_NODE_LOCAL, last);
    mesh.arc(start, CB_NODE_LOCAL, last, CB_NODE_LOCAL, input_local);
    CBType::ResolvedLocal link{};
    link.delta = remote - start;
    link.target_cb_type_id = sink.cb_type->type_id;
    link.target_nodes.setBit(input_local);
    tile.cb_type->local_by_local[last].push_back(link);
    mesh.finalize();

    NodeMask pins;
    pins.setBit(input_local);
    RouteEndpoints endpoints;
    Tile *targets[]{&sink};
    endpoints.terminal_tiles = targets;
    // Accept only the mapped LOCAL beyond the dedicated link.
    // Called by the forward trace when it reaches the neighboring Tile.
    endpoints.local_terminal = [&](Tile &target, int local, Route &terminal)
    {
        if (&target != &sink || local != input_local)
            return false;
        terminal.push_back(mesh.pin(remote, local, false));
        return true;
    };
    for (int limit : {2, 3})
    {
        const auto landing = visitLanding({tile, pins},
            LandingAnchor{tile, anchor_node},
            {.max_depth = limit});
        require(landing.success == (limit == 3) && landing.fragments.size() == (limit == 3 ? 5 : 0),
                "reverse Landing lost the shorter LOCAL path or exceeded STEP");
        TraceRouteForward trace;
        trace.docking = &endpoints;
        trace.max_hops = limit;
        const bool reached = trace.visitForward(&tile, CB_NODE_LOCAL, first, remote);
        require(reached == (limit == 3) && trace.fragments.size() == (limit == 3 ? 4 : 0),
                "forward trace lost the dedicated link after the JOINT detour or exceeded STEP");
    }
    mesh.audit();
}

// Verify shared STEP depth and typed leases for forward and reverse local paths.
// Called by runRoutingEngineRegression() for 3.24_local_search_shares_step_depth.
void case324()
{
    checkLandingDepth(false);
    checkLandingDepth(true);
    checkReverseDepth();
    checkLocalTakeoff(4);
    checkLocalTakeoff(5);
    checkLocalTakeoff(6);
    checkLocalTakeoff(6, true);
    checkPinShortcut(false);
    checkPinShortcut(true);
    checkLinkedShortcut();
}

} // namespace routing_engines
