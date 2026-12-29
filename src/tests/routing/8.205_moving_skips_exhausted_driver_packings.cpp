#include "Mesh.h"
#include "MovingRollback.h"
#include "RouteMoving.h"
#include "RouteTaskObserver.h"
#include "on_return.h"

#include <algorithm>
#include <utility>

namespace routing_engines
{
static void checkDriverOutputRestart(bool allow_restart)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord old{2, 4}, fork{3, 4}, left{3, 6}, right{5, 4};
    constexpr Coord rejected{3, 3}, selected{5, 3}, sink{4, 3};
    auto &driver = mesh.cell(old, "driver", {{"O", true}}, true);
    auto &a = mesh.cell(left, "first", {{"I0", false}});
    auto &b = mesh.cell(right, "second", {{"I0", false}});
    auto &load = mesh.cell(sink, "trigger", {{"I0", false}});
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
    mesh.jump(rejected, sink, output_local, 45, 0, true);
    mesh.arc(sink, CB_NODE_DST, 45, CB_NODE_LOCAL, input_local);
    mesh.jump(selected, sink, output_local, 46, 1, true);
    mesh.arc(sink, CB_NODE_DST, 46, CB_NODE_LOCAL, input_local);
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
    const auto request_child = [&](const Task &, std::string_view operation, bool entering)
    {
        if (allow_restart && entering && operation == "driverMoving" && !requested)
            requested = !pnr::MovingRollback::requestChildMove();
    };
    // Simulate a held neighbor requesting permission to move before probing driver positions.
    // Called by RouteTaskObserver when the first driver search starts.
    const RouteTaskObserver::Callback observer = request_child;
    const auto *previous = std::exchange(RouteTaskObserver::current, &observer);
    const on_return restore([&]
    {
        RouteTaskObserver::current = previous;
        moving_depth_limit = limit;
    });
    // Restore the observer and the placement limit after either outcome.
    // Called on return from checkDriverOutputRestart().
    pnr::RouteDesign::MovingConnectionFailure parent;
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason, nullptr, nullptr, nullptr, &parent);
    const auto rejected_placement = [](const std::string &decision)
    {
        return decision.contains("MOVING_DRIVER_REJECT") && decision.contains("site=(3,3)/3");
    };
    // Count a trial only when the reached placement was actually rejected.
    // Called by count_if() after the driver trace returns.
    require(std::ranges::count_if(router.failure_decisions, rejected_placement) == 1,
            "the disconnected driver slot must consume exactly one trial");
    require(requested == allow_restart && connected == allow_restart, "unexpected driver result " + reason);
    require(driver.coord == (connected ? selected : old), "incorrect driver placement");
    require(router.routeTaskIsComplete(trigger) == connected && router.routeTaskIsComplete(first) &&
            router.routeTaskIsComplete(second), "the trigger or a retained branch has the wrong state");
    if (connected)
    {
        require(mesh.route(first).front().from == selected && mesh.route(second).front().type == Wire::WIRE_FORK &&
                mesh.route(second).front().to == fork, "lost the shared output fork");
        require(!mesh.tile(rejected).isPinNodeLeased(output_local), "the rejected driver pin stayed leased");
    }
    else
    {
        expectPath(mesh.route(first), original);
        expectPath(mesh.route(second), follower);
    }
    mesh.audit();
}
// Keep the second pass available for a driver slot that reaches both the trigger and the fork.
// Called by case8205() with and without permission to start the second pass.

void case8205()
{
    checkDriverOutputRestart(false);
    checkDriverOutputRestart(true);
}
// Check exhaustion of the held driver trials before enabling child moves.
// Called by runRoutingEngineRegression() for 8.205_moving_skips_exhausted_driver_packings.
}
