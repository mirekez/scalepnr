#include "Mesh.h"
#include "TraceRouteForward.h"
#include "TraceRouteBackward.h"
#include "on_return.h"
#include "RouteTaskObserver.h"

#include <utility>

namespace routing_engines
{
// Distinguish isolated Crossbar traversal from a linked forward or backward search.
// Called by checkDedicatedInput() with the incoming DST connected.
static void checkDedicatedLinkBoundary(Mesh &mesh, fpga::Tile &relay, fpga::Tile &sink)
{
    using namespace fpga;
    using namespace pnr;
    const LocalNodePath source{{&relay, CB_NODE_LOCAL, 74}, nullptr};
    const LocalNodePath input{{&sink, CB_NODE_LOCAL, secondary_local}, nullptr};
    const auto available = [](const LocalNodePath &, const LocalSearchNode &) { return true; };
    const auto exhausted = [](const LocalNodePath &) {};
    // Accept the input only after crossing the dedicated link.
    // Called by both the isolated and linked forward searches.
    const auto remote = [&](const LocalNodePath &path)
    {
        return path.node.tile == &sink && path.node.node == secondary_local
            ? SearchStep::done : SearchStep::expand;
    };
    const LocalPathSearch output{remote, available, exhausted, true};
    require(!visitAllLocalForward(LocalPinWalk{output, source}), "local output search left the source Crossbar");
    RouteSearchBudget short_budget{"limited dedicated link", 2};
    require(!visitAllDedicatedOutputs(mesh.device, 1, output, source, short_budget) && !short_budget.states_left,
            "entering the second Crossbar refilled the forward state allowance");
    RouteSearchBudget full_budget{"dedicated link", 4};
    require(visitAllDedicatedOutputs(mesh.device, 1, output, source, full_budget) && !full_budget.states_left,
            "forward search missed the four-node dedicated path");

    RouteSearchBudget from_dst{"dedicated link via a relay", 5};
    const LocalNodePath arrival{{&relay, CB_NODE_DST, 66}, nullptr};
    require(visitAllDedicatedOutputs(mesh.device, 1, output, arrival, from_dst) && !from_dst.states_left,
            "forward search lost the relay between the incoming DST and dedicated link");

    // Require the exact incoming DST on the remote Tile.
    // Called by both the isolated and linked backward searches.
    const auto ingress = [&](const LocalNodePath &path)
    {
        return path.node.tile == &relay && path.node.type == CB_NODE_DST && path.node.node == 66
            ? SearchStep::done : SearchStep::expand;
    };
    const LocalPathSearch backward{ingress, available, exhausted};
    auto index = buildBackwardResolveIndex(mesh.device, sink.coord, 1);
    require(!visitAllLocalBackward(LocalPinWalk{backward, input}), "local input search left the sink Crossbar");
    require(!visitAllDedicatedInputs(index, 0, backward, input), "reverse search ignored its radius");
    require(visitAllDedicatedInputs(index, 1, backward, input), "reverse search missed the remote DST");

    auto &driver = mesh.tile({5, 7});
    // The dedicated link is one Tile long. The driver is three Tiles from the input.
    auto jumps = buildBackwardResolveIndex(mesh.device, sink.coord, 3);
    const auto &outputs = driver.cb_type->local_src.get(output_local).nodes;
    // Prove the incoming JUMP separately from the following dedicated LOCAL link.
    // Called by visitAllFastForward() for each reachable target of the driver output.
    const auto check_reverse = [&](int src, const TileJumpTarget &target)
    {
        if (target.tile != &relay || target.dst_node != 66)
            return false;
        // Require the reverse traversal to identify the exact live departure.
        // Called by visitAllFastBackward() from the forward JUMP callback.
        const auto match = [&](const BackwardResolveSource &from, CrossbarTransit)
        {
            return from.tile == &driver && from.src == src;
        };
        return TraceRouteBackward{}.visitAllFastBackward(TraceRouteBackward::IncomingJumps{
            jumps, relay, 66, driver.coord - relay.coord, match, [] { return false; }});
    };
    require(TraceRouteForward{}.visitAllFastForward(TraceRouteForward::DirectJumps{
                driver, relay.coord - driver.coord, outputs, check_reverse}),
            "the two JUMP directions disagree about the driver of the dedicated link");

    RouteEndpoints endpoints;
    std::array<Tile *, 1> targets{&sink};
    endpoints.terminal_tiles = targets;
    // Finish only at the input pin beyond the second Crossbar's LOCAL chain.
    // Called by TraceRouteForward through landing_detail::appendReachedLanding().
    endpoints.local_terminal = [&](Tile &tile, int local, Route &)
    {
        return &tile == &sink && local == secondary_local;
    };
    TraceRouteForward unmatched;
    unmatched.docking = &endpoints;
    require(!relay.cb_type->local_by_local.get(75).empty() &&
            mesh.device.resolveLocalTargets(relay, 75).empty(),
            "expected a dedicated link for a different neighboring Crossbar type");
    require(!unmatched.visitForward(&relay, CB_NODE_LOCAL, 75, sink.coord, 0) && unmatched.expanded == 1,
            "a link for a different neighbor started an extra Crossbar scan");

    TraceRouteForward trace;
    trace.docking = &endpoints;
    require(trace.visitForward(&relay, CB_NODE_LOCAL, 74, sink.coord, 0) && trace.fragments.size() == 3 &&
            trace.fragments.front().from == relay.coord && trace.fragments.front().to == sink.coord &&
            trace.fragments.back().to_node == secondary_local,
            "forward trace failed to retain the dedicated edge and both local edges");
    require(!relay.cb.route_visits && !sink.cb.route_visits &&
            !relay.cb.local_busy.nodes.testBit(74) && !sink.cb.local_busy.nodes.testBit(78),
            "the dedicated trace leaked a Tile visit or intermediate LOCAL");
}

// Test whether Moving follows an incoming LOCAL to the actual source of I1.
// Called by case8118() with and without a JUMP feeding the remote end of the link.
static void checkDedicatedInput(bool driven)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, old{8, 4}, first{3, 4}, connected{5, 4};
    constexpr Coord relay{3, 5}, control{5, 7};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &other = mesh.cell(control, "control", {{"O", true}});
    auto &sink = mesh.cell(old, "sink", {{"I0", false}, {"I1", false}}, true);
    driver.outline.fixed = other.outline.fixed = true;
    mesh.packable(first);
    mesh.packable(connected);
    auto &net = mesh.net(driver, "O", sink, "I0", "trigger");
    auto &input = mesh.net(other, "O", sink, "I1", "control");
    auto trigger = mesh.task(net, driver, sink);
    auto sibling = mesh.task(input, other, sink, "I1");
    const auto nearer = mesh.line({source, first});
    const auto expected = mesh.line({source, connected});
    Route other_path{mesh.pin(control, output_local, true),
                     mesh.jump(control, connected, output_local, 65, 1, true)};
    mesh.ground(other_path, connected, 65, secondary_local);

    CBType::ResolvedLocal link{};
    link.delta = first - relay;
    link.target_node_type = CB_NODE_LOCAL;
    link.target_cb_type_id = mesh.tile(first).cb_type->type_id;
    link.target_nodes.setBit(74);
    mesh.tile(relay).cb_type->local_by_local[74].push_back(link);
    // The same source type also describes a link valid only beside another Tile type.
    link.target_cb_type_id = mesh.tile(control).cb_type->type_id;
    mesh.tile(relay).cb_type->local_by_local[75].push_back(link);
    mesh.arc(relay, CB_NODE_LOCAL, 75, CB_NODE_LOCAL, 76);
    mesh.arc(first, CB_NODE_LOCAL, 74, CB_NODE_LOCAL, 78);
    mesh.arc(first, CB_NODE_LOCAL, 78, CB_NODE_LOCAL, secondary_local);
    if (driven)
    {
        mesh.jump(control, relay, output_local, 66, 2, true);
        mesh.arc(relay, CB_NODE_DST, 66, CB_NODE_LOCAL, 74);
    }
    mesh.finalize();
    if (driven)
        checkDedicatedLinkBoundary(mesh, mesh.tile(relay), mesh.tile(first));
    auto &router = mesh.router;
    router.moving_stage = true;
    bool attempted_first = false;
    // Detect a premature placement even if a later retry succeeds.
    // Called by TaskCongestionDiagnostic for each recursive connection.
    const auto observe = [&](const Task &task, std::string_view, bool entering)
    {
        if (entering && task.to == &sink && task.to_port == "I1" && sink.coord == first)
            attempted_first = true;
    };
    using pnr::route_detail::RouteTaskObserver;
    const RouteTaskObserver::Callback callback(observe);
    const auto previous = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = previous; });
    std::string reason;
    const bool complete = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(attempted_first == driven, "Moving must try the nearer I1 only when its link has a source");
    require(complete, reason);
    require(sink.coord == (driven ? first : connected) && router.routeTaskIsComplete(trigger) &&
                router.routeTaskIsComplete(sibling), "Moving failed to connect both inputs at the correct site");
    expectPath(mesh.route(trigger), driven ? nearer : expected);
    if (!driven)
        expectPath(mesh.route(sibling), other_path);
    mesh.audit();
}

// Distinguish a floating link from a driven link before committing the sink site.
// Called by runRoutingEngineRegression() for 8.118.
void case8118()
{
    checkDedicatedInput(false);
    checkDedicatedInput(true);
}
}
