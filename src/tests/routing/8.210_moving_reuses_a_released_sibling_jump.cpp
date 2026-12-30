#include "Mesh.h"
#include "MovedSourceTrunks.h"
#include "RouteFork.h"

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

// Protect proved trunks while making their superseded approaches available to later trees.
// Called by runRoutingEngineRegression() for 8.210_moving_reuses_a_released_sibling_jump.
void case8210()
{
    checkSiblingJump(false);
    checkSiblingJump(true);
}
} // namespace routing_engines
