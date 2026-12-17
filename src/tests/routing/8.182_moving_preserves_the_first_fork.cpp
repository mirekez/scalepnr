#include "RouteMoving.h"
#include "Mesh.h"
#include "MovedSourceTrunks.h"

namespace routing_engines
{
static void checkMovedFork(bool backward, bool move_owner, bool blocked, bool reuse_exit = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    const Coord old{2, 4}, placed{3, 3}, fork{3, 4}, left{3, 6}, right{5, 4};
    auto &driver = mesh.cell(old, "driver", {{"O", true}});
    auto &a = mesh.cell(left, "first", {{"I0", false}});
    auto &b = mesh.cell(right, "second", {{"I0", false}});
    auto &net = mesh.net(driver, "O", a, "I0", "shared");
    mesh.net(driver, "O", b, "I0", "shared");
    const auto first = mesh.task(net, driver, a);
    const auto second = mesh.task(net, driver, b);
    Route original = mesh.line({old, fork, left});
    Route tail{mesh.jump(fork, right, anchor_node)};
    tail.front().pos = ROUTE_POS_FORK;
    tail.front().owns_dst = false;
    mesh.ground(tail, right, anchor_node);
    if (reuse_exit)
    {
        // The old SRC is the only predecessor of the fork, now fed by another DST.
        mesh.jump(placed, old, output_local, 44, 0, true);
        mesh.arc(old, CB_NODE_DST, 44, CB_NODE_SRC, original[1].jump);
    }
    else if (blocked)
        mesh.jump(placed, {4, 3}, output_local, 45, 0, true);
    else
        mesh.jump(placed, fork, output_local, anchor_node, 0, true);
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

    driver.coord = placed;
    driver.tile.set(static_cast<Referable<Tile> *>(&mesh.tile(placed)));
    pnr::MovedSourceTrunks plan;
    const bool ready = plan.prepare(mesh.router, {&net}, {&driver}, backward);
    require(ready != blocked, backward ? "backward trunk proof" : "forward trunk proof");
    if (blocked)
    {
        driver.coord = old;
        driver.tile.set(static_cast<Referable<Tile> *>(&mesh.tile(old)));
        expectPath(mesh.route(first), original);
        expectPath(mesh.route(second), follower);
        mesh.audit();
        return;
    }
    require(plan.trunks.size() == 1 && plan.retained.size() == 2, "both destinations share a fork");
    plan.install();
    std::vector<Task> affected;
    mesh.router.unrouteSourceTree(net, &driver, "O", affected, false, true, false, &plan);
    require(affected.empty(), "neither preserved fanout needs a new route");
    require(mesh.router.routeTaskIsComplete(first) && mesh.router.routeTaskIsComplete(second),
            "both fanouts must remain connected");
    require(mesh.tile(old).cb.src_busy.nodes.testBit(original[1].jump) == reuse_exit,
            "the old SRC lease must match the new trunk");
    require(!mesh.tile(old).cb.local_busy.nodes.testBit(output_local), "stale output LOCAL");
    require(mesh.route(first).front().from == placed &&
            mesh.route(second).size() == tail.size() + 1 &&
            mesh.route(second).front().type == Wire::WIRE_FORK &&
            mesh.route(second).front().to == fork &&
            mesh.route(second).front().to_node_type == CB_NODE_DST &&
            mesh.route(second).front().to_node == anchor_node,
            "only the first route may store the replacement trunk");
    mesh.audit();

    driver.coord = old;
    driver.tile.set(static_cast<Referable<Tile> *>(&mesh.tile(old)));
    pnr::MovedSourceTrunks again;
    require(again.prepare(mesh.router, {&net}, {&driver}, backward) && again.retained.size() == 2,
            "the next move must find the tree through its fork");
    again.install();
    require(mesh.route(first).front().from == old && mesh.route(second).size() == tail.size() + 1,
            "returning to the old driver must replace only the owner path");
    mesh.audit();

    if (reuse_exit)
    {
        require(unrouteNetRoute(net, 0), "remove the current trunk owner");
        require(mesh.route(first).empty() && mesh.route(second).front().from == old &&
                mesh.router.routeTaskIsComplete(second), "owner deletion disconnected the remaining branch");
        mesh.audit();
        require(unrouteNetRoute(net, id), "remove the final branch");
        require(!mesh.tile(fork).cb.dst_busy.nodes.testBit(anchor_node), "the last removal leaked the fork");
        mesh.audit();
        return;
    }

    const auto &kept = move_owner ? second : first;
    const auto &moved = move_owner ? first : second;
    require(invalidateMovedSinkRoutes({{&net, move_owner ? 0u : id}}), "detach moved input");
    const auto &prefix = mesh.route(moved);
    require(prefix.size() == 1 && prefix.front().type == Wire::WIRE_FORK &&
            prefix.front().to == fork && prefix.front().to_node == anchor_node &&
            mesh.route(kept).front().from == old,
            "the survivor must own the trunk and the moved input must retain only its fork");
    Tile *start = nullptr;
    int dst = -1;
    std::string name;
    require(pnr::partialRouteEndpoint(prefix, start, dst, name) &&
            start == &mesh.tile(fork) && dst == anchor_node &&
            movingConnectedPrefixSize(net.routes[move_owner ? 0 : id]) == 1,
            "the retained reference must be a usable Moving start");
    require(mesh.router.routeTaskIsComplete(kept) && !mesh.router.routeTaskIsComplete(moved),
            "only the moved sink should need routing");
    mesh.audit();
}
// Exercise both directions and both ownership roles at a shared fork.
// Called by case8182().

void case8182()
{
    for (bool backward : {false, true})
    {
        checkMovedFork(backward, false, true);
        checkMovedFork(backward, false, false);
        checkMovedFork(backward, true, false);
        checkMovedFork(backward, true, false, true);
    }
}
// Check failed and successful driver moves followed by a sink move.
// Called by the routing regression dispatcher.
// Each case owns a fresh fabric, placement and set of physical leases.
}
