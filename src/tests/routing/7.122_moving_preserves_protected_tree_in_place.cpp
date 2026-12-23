#include "Mesh.h"
#include "MovingRollback.h"

namespace routing_engines
{
static void checkProtectedInput(bool move_driver)
{
    Mesh mesh(10, 10);
    constexpr Coord old{2, 4}, selected{5, 4}, fixed{8, 4}, root{2, 2};
    auto &driver = mesh.cell(move_driver ? old : fixed, "driver", {{"O", true}, {"I1", false}}, move_driver);
    auto &sink = mesh.cell(move_driver ? fixed : old, "sink", {{"I0", false}, {"I1", false}}, !move_driver);
    auto &moving = move_driver ? driver : sink;
    auto &held = move_driver ? sink : driver;
    held.outline.fixed = true;
    mesh.packable(selected);
    auto &buffer = mesh.cell(root, "tree_root", {{"O", true}});
    auto &net = mesh.net(driver, "O", sink, "I0", "signal");
    auto &tree = mesh.net(buffer, "O", moving, "I1", "protected");
    tree.route_protected = true;
    buffer.conns.front().port_ref->is_global = true;
    auto task = mesh.task(net, driver, sink);
    const auto input = mesh.task(tree, buffer, moving, "I1");
    const auto existing = mesh.line({root, old}, output_local, secondary_local);
    const auto expected = move_driver ? mesh.line({selected, fixed}) : mesh.line({fixed, selected});
    mesh.finalize();
    mesh.store(input, existing);

    pnr::MovingRollback parent;
    mesh.router.moving_stage = true;
    std::string reason;
    const bool moved = move_driver ? mesh.router.moveUnfinishedTrunk(task, nullptr, &reason)
                                   : mesh.router.moveSinkAndReconnect(task, nullptr, &task, &reason);
    require(moved, reason);
    require(moving.coord == selected && mesh.router.clock_routes_dirty,
            "Moving must leave the protected connection to its dedicated router");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(input), existing);
    const auto [copied, sites] = pnr::MovingRollback::changingLocalRoots(tree, root, old);
    require(copied == 1 && sites == 2, move_driver ? "driver Moving copied the protected tree"
                                                  : "sink Moving copied the protected tree");
    mesh.audit();
}
// Move one endpoint with a protected input and measure whether the enclosing move copied its tree.
// Called by case7122() for driver and sink relocation.

void case7122()
{
    checkProtectedInput(true);
    checkProtectedInput(false);
}
// Verify both directions leave the protected tree leased without copying its paths.
// Called by runRoutingEngineRegression() for 7.122_moving_preserves_protected_tree_in_place.

} // namespace routing_engines
