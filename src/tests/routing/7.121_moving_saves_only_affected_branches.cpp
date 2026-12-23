#include "Mesh.h"
#include "MovingRollback.h"
#include "RouteFork.h"

namespace routing_engines
{
static void checkPrefixTransfer(bool with_fork)
{
    using namespace fpga;
    Mesh mesh(10, 10);
    constexpr Coord source{3, 4}, fork{5, 4}, sink{7, 4}, sibling{5, 6};
    constexpr Coord north{3, 2}, south{3, 7};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &receiver = mesh.cell(sink, "receiver", {{"I0", false}});
    auto &neighbor = mesh.cell(sibling, "neighbor", {{"I0", false}});
    auto &other_driver = mesh.cell(north, "unrelated_driver", {{"O", true}});
    auto &other_sink = mesh.cell(south, "unrelated_sink", {{"I0", false}});
    auto &signal = mesh.net(driver, "O", receiver, "I0", "signal");
    auto &crossing = mesh.net(other_driver, "O", other_sink, "I0", "crossing");
    const auto owner = mesh.task(signal, driver, receiver);
    const auto transit = mesh.task(crossing, other_driver, other_sink);
    const auto trunk = mesh.line({source, fork, sink});
    const auto through = mesh.line({north, source, south});
    Task child;
    Route branch;
    if (with_fork)
    {
        mesh.net(driver, "O", neighbor, "I0", "signal");
        auto &alias = mesh.module->nets.emplace_back();
        alias.name = "sibling_binding";
        child = mesh.task(alias, driver, neighbor);
        branch = {mesh.jump(fork, sibling, anchor_node)};
        branch.back().pos = pnr::route_detail::ROUTE_POS_FORK;
        branch.back().owns_dst = false;
        mesh.ground(branch, sibling, anchor_node);
    }

    mesh.finalize();
    const auto index = mesh.store(owner, trunk);
    mesh.store(transit, through);
    if (with_fork)
    {
        require(pnr::commitPreparedRoute(branch), "cannot lease the private branch");
        pnr::route_detail::fillTilePinEndpoint(branch.back(), neighbor, "I0", TILE_PIN_INPUT);
        branch.insert(branch.begin(), forkAfter(trunk[1]));
        neighbor.wires.push_back(branch);
        const auto slot = attachNetRoute(*child.net, neighbor, 0, &driver, &neighbor, "O", "I0", child.net_name);
        registerNetRouteTiles(*child.net, neighbor.wires.front(), slot);
    }

    mesh.audit();

    pnr::MovingRollback parent;
    {
        pnr::MovingRollback nested;
        require(invalidateMovedSinkRoutes({{&signal, index}}), "failed to detach the moved sink");
        if (with_fork)
            require(!mesh.route(child).empty() && mesh.route(child).front().type != Wire::WIRE_FORK &&
                        mesh.router.routeTaskIsComplete(child),
                    "the sibling did not inherit the trunk");
    }

    // A first change still has to capture the independent route through the same Tile.
    const auto [copied, sites] = pnr::MovingRollback::changingLocalRoots(crossing, north, south);
    require(copied == 1 && sites == 3, "prefix transfer already copied an unrelated transit net");
    parent.restore();
    expectPath(mesh.route(owner), trunk);
    expectPath(mesh.route(transit), through);
    if (with_fork)
        require(mesh.route(child).size() == branch.size() && mesh.route(child).front().type == Wire::WIRE_FORK &&
                    mesh.router.routeTaskIsComplete(child),
                "rejecting the parent left the sibling owning a second copy of the trunk");
    mesh.audit();
}
// Detach a moved sink and verify the enclosing move protects only the affected signal tree.
// Called by case7121() with an independent crossing and an optional surviving fork.

void case7121()
{
    checkPrefixTransfer(false);
    checkPrefixTransfer(true);
}
// Exercise both legacy prefix checks and promotion of a separate binding for the same output.
// Called by runRoutingEngineRegression() for 7.121_moving_saves_only_affected_branches.

} // namespace routing_engines
