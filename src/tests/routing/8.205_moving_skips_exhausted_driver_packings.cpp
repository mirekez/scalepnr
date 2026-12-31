#include "Mesh.h"
#include "MovingRollback.h"
#include "RouteMoving.h"
#include "RouteTaskObserver.h"
#include "on_return.h"

#include <algorithm>
#include <utility>

namespace routing_engines
{
// Check that the relocated driver retains its fork and can still serve the trigger from the same LOCAL.
// Called by case8205() with and without permission to start the second pass.
static void checkMovedDriverOutput(bool allow_restart, bool local_trigger = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord old{2, 4}, fork{3, 4}, left{3, 6}, right{5, 4};
    constexpr Coord rejected{3, 3}, selected{5, 3}, sink{4, 3};
    auto &driver = mesh.cell(old, "driver", {{"O", true}}, true);
    auto &a = mesh.cell(left, "first", {{"I0", false}});
    auto &b = mesh.cell(right, "second", {{"I0", false}});
    if (local_trigger)
        mesh.tile(selected).tile_type->pin_map.nodes[{"LUT6", "I0", 11}].setBit(input_local);
    auto &load = mesh.cell(local_trigger ? selected : sink, "trigger", {{"I0", false}},
                           false, "LUT6", local_trigger ? 11 : 3);
    auto &net = mesh.net(driver, "O", a, "I0", "shared");
    mesh.net(driver, "O", b, "I0", "shared");
    mesh.net(driver, "O", load, "I0", "shared");
    const auto first = mesh.task(net, driver, a);
    const auto second = mesh.task(net, driver, b);
    auto trigger = mesh.task(net, driver, load);
    const auto original = mesh.line({old, fork, left});
    Route tail{mesh.jump(fork, right, anchor_node)};
    tail.front().pos = ROUTE_POS_FORK;
    tail.front().owns_dst = false;
    mesh.ground(tail, right, anchor_node);
    mesh.packable(rejected);
    mesh.packable(selected);
    if (local_trigger)
        mesh.arc(selected, CB_NODE_LOCAL, output_local, CB_NODE_LOCAL, input_local);
    else
    {
        mesh.jump(rejected, sink, output_local, 45, 0, true);
        mesh.arc(sink, CB_NODE_DST, 45, CB_NODE_LOCAL, input_local);
        mesh.jump(selected, sink, output_local, 46, 1, true);
        mesh.arc(sink, CB_NODE_DST, 46, CB_NODE_LOCAL, input_local);
    }
    mesh.jump(selected, fork, output_local, anchor_node, 0, true);
    mesh.finalize();
    mesh.store(first, original);
    const auto &live = mesh.route(first);
    Route follower(live.begin(), live.begin() + 2);
    for (auto &wire : follower)
    {
        wire.shared = true;
        wire.owns_anchor = false;
    }
    require(pnr::commitPreparedRoute(tail), "cannot install follower");
    fillTilePinEndpoint(tail.back(), b, "I0", TILE_PIN_INPUT);
    follower.insert(follower.end(), tail.begin(), tail.end());
    b.wires.push_back(follower);
    const size_t id = attachNetRoute(net, b, 0, &driver, &b, "O", "I0", second.net_name);
    registerNetRouteTiles(net, b.wires[0], id);
    mesh.audit();

    auto &router = mesh.router;
    router.moving_stage = true;
    const auto limit = std::exchange(moving_depth_limit, 1);
    bool requested = false;
    // Simulate a held neighbor requesting permission to move before probing driver positions.
    // Called by RouteTaskObserver when the first driver search starts.
    const auto request_child = [&](const Task &, std::string_view operation, bool entering)
    {
        if (allow_restart && entering && operation == "driverMoving" && !requested)
            requested = !pnr::MovingRollback::requestChildMove();
    };
    const RouteTaskObserver::Callback observer = request_child;
    const auto *previous = std::exchange(RouteTaskObserver::current, &observer);
    // Restore the observer and the placement limit after either outcome.
    // Called on return from checkMovedDriverOutput().
    const on_return restore([&]
    {
        RouteTaskObserver::current = previous;
        moving_depth_limit = limit;
    });
    pnr::RouteDesign::MovingConnectionFailure parent;
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason, nullptr, nullptr, nullptr, &parent);
    // Count a trial only when the reached placement was actually rejected.
    // Called by count_if() after the driver trace returns.
    const auto rejected_placement = [](const std::string &decision)
    {
        return decision.contains("MOVING_DRIVER_REJECT") && decision.contains("site=(3,3)/3");
    };
    require(std::ranges::count_if(router.failure_decisions, rejected_placement) == !local_trigger,
            "only a remote trigger should reach the disconnected driver slot");
    require(requested == allow_restart && connected == (allow_restart || local_trigger), "unexpected driver result " + reason);
    require(driver.coord == (connected ? selected : old), "incorrect driver placement");
    require(router.routeTaskIsComplete(trigger) == connected && router.routeTaskIsComplete(first) &&
            router.routeTaskIsComplete(second), "the trigger or a retained branch has the wrong state");
    if (connected)
    {
        require(mesh.route(first).front().from == selected && mesh.route(second).front().type == Wire::WIRE_FORK &&
                mesh.route(second).front().to == fork, "lost the shared output fork");
        require(!mesh.tile(selected).cb.local_busy.nodes.testBit(output_local),
                "the installed branch marked the driver output as a busy LOCAL");
        if (local_trigger)
        {
            const auto &path = mesh.route(trigger);
            require(path.size() == 3 && path[1].type == Wire::WIRE_ROUTE_EDGE &&
                    path[1].from_node_type == CB_NODE_LOCAL && path[1].from_node == output_local &&
                    path[1].to_node_type == CB_NODE_LOCAL && path[1].to_node == input_local &&
                    mesh.tile(selected).isPinNodeLeased(input_local),
                    "the local trigger must share the output and own its input");
        }
        require(!mesh.tile(rejected).isPinNodeLeased(output_local), "the rejected driver pin stayed leased");
    }
    else
    {
        expectPath(mesh.route(first), original);
        expectPath(mesh.route(second), follower);
    }
    mesh.audit();
}

// Prefer a driver site whose input connected before its other sink needed to move.
// Called by case8205() with the trigger sink held by its enclosing move.
static void checkDriverWithConnectedInput()
{
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord old{2, 4}, first{6, 4}, next{5, 4}, fixed{8, 4};
    constexpr Coord supply{5, 1}, isolated{6, 1}, prior{2, 7}, moved{5, 7};
    auto &source = mesh.cell(supply, "upstream", {{"O", true}}, true);
    auto &driver = mesh.cell(old, "driver", {{"I0", false}, {"O", true}}, true);
    auto &sink = mesh.cell(fixed, "held", {{"I0", false}}, true);
    auto &child = mesh.cell(prior, "sibling", {{"I0", false}}, true);
    mesh.packable(first);
    mesh.packable(next);
    mesh.packable(moved);
    auto &net = mesh.net(driver, "O", child, "I0", "shared");
    mesh.net(driver, "O", sink, "I0", "shared");
    auto trigger = mesh.task(net, driver, sink);
    auto other = mesh.task(net, driver, child);
    auto input = mesh.task(mesh.net(source, "O", driver, "I0", "feed"), source, driver);
    mesh.store(other, mesh.line({old, prior}));
    mesh.jump(first, fixed, output_local, 30, 0, true);
    mesh.arc(fixed, fpga::CB_NODE_DST, 30, fpga::CB_NODE_LOCAL, input_local);
    mesh.line({isolated, first});
    mesh.line({next, fixed});
    mesh.line({supply, next});
    mesh.line({next, moved});
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(&sink);
    size_t upstream_moves = 0;
    // Count requests to relocate the upstream driver after a failed input.
    // Called by TaskCongestionDiagnostic during both placement passes.
    const auto observe = [&](const Task &task, std::string_view op, bool entering)
    {
        if (entering && op == "routeWithDriverMoving" && task.from == &source)
            ++upstream_moves;
    };
    const RouteTaskObserver::Callback observer = observe;
    const auto *previous = std::exchange(RouteTaskObserver::current, &observer);
    const on_return restore([&] { RouteTaskObserver::current = previous; });
    pnr::RouteDesign::MovingConnectionFailure parent;
    std::string reason;
    const bool ok = router.routeWithDriverMoving(trigger, nullptr, &reason, nullptr, nullptr, nullptr, &parent);
    require(ok && router.routeTaskIsComplete(trigger) && router.routeTaskIsComplete(input) &&
            router.routeTaskIsComplete(other), "failed to reconnect the driver and both sinks. " + reason);
    require(!upstream_moves && source.coord == supply && driver.coord == next && child.coord == moved,
            "expected to move the sibling without trying to relocate the upstream driver");
    mesh.audit();
}

// Check output rejection and input reuse when the driver placement search restarts.
// Called by runRoutingEngineRegression() for 8.205_moving_skips_exhausted_driver_packings.
void case8205()
{
    checkMovedDriverOutput(false, true);
    checkMovedDriverOutput(false);
    checkMovedDriverOutput(true);
    checkDriverWithConnectedInput();
}
}
