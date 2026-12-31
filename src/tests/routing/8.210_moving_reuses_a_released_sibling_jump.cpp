#include "Mesh.h"
#include "MovedSourceTrunks.h"
#include "RouteFork.h"
#include "RouteEndpoints.h"
#include "RouteHelpers.h"

namespace routing_engines
{
// Test transfer of a JUMP to a different output branch during the same placement proof.
// Called by case8210() with and without the direct path to the first fork.
static void checkSiblingJump(bool shortcut)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord old{1, 4}, placed{1, 2}, relay{3, 4}, first{5, 4}, second{3, 6};
    constexpr Coord left{7, 4}, upper{5, 2};
    auto &driver = mesh.cell(old, "driver", {{"O", true}});
    auto &receiver = mesh.cell(left, "receiver", {{"I0", false}});
    auto &sibling = mesh.cell(upper, "sibling", {{"I0", false}});
    auto &pair = mesh.cell(second, "pair", {{"I0", false}, {"I1", false}});
    auto &net = mesh.net(driver, "O", receiver, "I0", "trees");
    mesh.net(driver, "O", sibling, "I0", "trees");
    mesh.net(driver, "O", pair, "I0", "trees");
    mesh.net(driver, "O", pair, "I1", "trees");
    auto owner = mesh.task(net, driver, receiver);
    auto branch = mesh.task(net, driver, sibling);
    auto other = mesh.task(net, driver, pair);
    auto leaf = mesh.task(net, driver, pair, "I1");

    // Keep the shared arrival leased by the owner and register only the private branch.
    // Called by checkSiblingJump() for both the remote branch and the second local input.
    const auto store_branch = [&](const Task &task, Coord fork, Route tail)
    {
        tail.front().pos = ROUTE_POS_FORK;
        tail.front().owns_dst = false;
        mesh.store(task, tail);
        auto &path = task.to->wires.back();
        path.insert(path.begin(), routeFork(fork, CB_NODE_DST, anchor_node));
    };

    const auto original = mesh.line({old, relay, first, left});
    const auto direct = mesh.line({old, second});
    mesh.store(owner, original);
    Route remote{mesh.jump(first, upper, anchor_node)};
    mesh.ground(remote, upper, anchor_node);
    store_branch(branch, first, remote);
    mesh.store(other, direct);
    Route local;
    mesh.ground(local, second, anchor_node, secondary_local);
    store_branch(leaf, second, local);

    // The only path to the second fork uses the old first tree's JUMP to the relay.
    const auto expected = mesh.line({placed, old, relay, second});
    const auto expected_first = shortcut ? mesh.line({placed, first, left})
                                         : mesh.line({placed, old, relay, first, left});
    mesh.finalize();
    mesh.audit();
    driver.coord = placed;
    driver.tile.set(static_cast<Referable<Tile> *>(&mesh.tile(placed)));
    pnr::MovedSourceTrunks plan;
    require(plan.planReconnections(mesh.router, {&net}, {&driver}, true) && plan.retained.size() == 4,
            "the second tree could not use the first tree's released or shared JUMP");
    expectPath(mesh.route(owner), original);
    expectPath(mesh.route(other), direct);
    mesh.audit();

    plan.install();
    expectPath(mesh.route(owner), expected_first);
    expectPath(mesh.route(other), expected);
    const auto &start = mesh.route(other).front();
    require(shortcut ? start.type == Wire::WIRE_TILE_PIN : start.type == Wire::WIRE_FORK && start.to == relay,
            "the second tree must own a released JUMP and fork from a retained one");
    for (const auto &task : {owner, branch, other, leaf})
        require(mesh.router.routeTaskIsComplete(task), "lost a connection during trunk replacement");
    mesh.audit();
}

// Check whether two packed loads can leave an unreachable arrival as one physical input.
// Called by case8210() for a shared LOCAL and for independent LOCALs on the same DST.
static void checkSharedLanding(bool shared)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord old{1, 4}, placed{1, 2}, sink{4, 4};
    auto &driver = mesh.cell(old, "driver", {{"O", true}});
    auto &first = mesh.cell(sink, "first", {{"I0", false}});
    auto &second = mesh.cell(sink, "second", {{"I0", false}}, false, "LUT6", 7);
    auto &net = mesh.net(driver, "O", first, "I0", "loads");
    mesh.net(driver, "O", second, "I0", "loads");
    auto owner = mesh.task(net, driver, first);
    auto follower = mesh.task(net, driver, second);
    Route original{mesh.pin(old, output_local, true), mesh.jump(old, sink, output_local, anchor_node, 0, true)};
    mesh.arc(sink, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, input_local);
    pnr::appendRouteEdge(original, sink, CB_NODE_DST, anchor_node, sink, CB_NODE_LOCAL, input_local);
    original.push_back(mesh.pin(sink, input_local, false));
    mesh.jump(placed, sink, output_local, anchor_node + 1, 0, true);
    mesh.arc(sink, CB_NODE_DST, anchor_node + 1, CB_NODE_LOCAL, input_local);
    mesh.finalize();
    mesh.store(owner, original);
    Route branch;
    if (shared)
    {
        branch = {routeFork(sink, CB_NODE_LOCAL, input_local), mesh.pin(sink, input_local, false)};
        branch.back().shared = true;
        pnr::route_detail::fillTilePinEndpoint(branch.back(), second, "I0", TILE_PIN_INPUT);
        second.wires.push_back(branch);
        const auto binding = attachNetRoute(net, second, second.wires.size() - 1, &driver, &second,
                                            "O", "I0", follower.net_name);
        registerNetRouteTiles(net, second.wires.back(), binding);
    }
    else
    {
        mesh.arc(sink, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, secondary_local);
        pnr::appendRouteEdge(branch, sink, CB_NODE_DST, anchor_node, sink, CB_NODE_LOCAL, secondary_local);
        branch.push_back(mesh.pin(sink, secondary_local, false));
        mesh.store(follower, branch);
        auto &path = second.wires.back();
        path.insert(path.begin(), routeFork(sink, CB_NODE_DST, anchor_node));
    }

    mesh.audit();
    driver.coord = placed;
    driver.tile.set(static_cast<Referable<Tile> *>(&mesh.tile(placed)));
    pnr::MovedSourceTrunks plan;
    require(plan.planReconnections(mesh.router, {&net}, {&driver}, true) == shared,
            "only loads sharing the same physical input may change Landing together");
    require(plan.retained.empty(), "an unreachable arrival remained in the plan");
    mesh.audit();
}

// Protect proved trunks while making their superseded approaches available to later trees.
// Called by runRoutingEngineRegression() for 8.210_moving_reuses_a_released_sibling_jump.
void case8210()
{
    checkSiblingJump(false);
    checkSiblingJump(true);
    checkSharedLanding(false);
    checkSharedLanding(true);
}
} // namespace routing_engines
