#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
static void checkDownstreamMove(bool alternate)
{
    Mesh mesh;
    constexpr Coord start{0, 3}, original{9, 3}, first{4, 3}, second{6, 3};
    constexpr Coord tree_site{9, 8}, spare{4, 2}, load_site{6, 6};
    auto &source = mesh.cell(start, "source", {{"O", true}});
    auto &driver = mesh.cell(original, "driver", {{"I0", false}, {"O", true}}, true);
    auto &tree = mesh.cell(tree_site, "tree", {{"I0", false}, {"O", true}}, true);
    auto &load = mesh.cell(load_site, "load", {{"I0", false}});
    source.outline.fixed = load.outline.fixed = true;
    mesh.packable(first);
    mesh.packable(spare);
    auto &request = mesh.net(source, "O", driver, "I0", "trigger");
    auto &output = mesh.net(driver, "O", tree, "I0", "output");
    auto &branches = mesh.net(tree, "O", load, "I0", "branches");
    for (int i = 0; i < 15; ++i)
    {
        auto &leaf = mesh.cell({i % 8, 8 + i / 8}, "leaf" + std::to_string(i), {{"I0", false}});
        mesh.net(tree, "O", leaf, "I0", "branches");
    }
    auto trigger = mesh.task(request, source, driver);
    auto downstream = mesh.task(output, driver, tree);
    auto branch = mesh.task(branches, tree, load);
    mesh.line({start, {2, 3}, first});
    mesh.line({first, spare});
    mesh.line({spare, load_site});
    if (alternate)
    {
        mesh.packable(second);
        mesh.line({start, {2, 3}, first, second});
        mesh.line({second, tree_site});
    }
    mesh.store(downstream, mesh.line({original, {9, 6}, tree_site}));
    mesh.store(branch, mesh.line({tree_site, load_site}));
    mesh.finalize();
    auto &router = mesh.router;
    startMovingStageTimers(router);
    router.moving_stage = true;
    std::string reason;
    const bool connected = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(connected && !router.routeStageSearchCancelled(), "failed downstream move. " + reason);
    require(driver.coord == (alternate ? second : first) && tree.coord == (alternate ? tree_site : spare),
            "Moving did not use the expected driver and downstream positions");
    require(router.routeTaskIsComplete(trigger) && router.routeTaskIsComplete(downstream) &&
            router.routeTaskIsComplete(branch), "lost a route while changing position");
    mesh.audit();
}
// Allow the downstream driver to move only when changing the upstream placement cannot save it.
// Called by case8148() with one and two possible upstream sites.
// Separate logical loads establish the fanout independently of the one previously routed branch.

void case8148()
{
    checkDownstreamMove(false);
    checkDownstreamMove(true);
}
// Compare the last placement fallback with a placement that keeps the downstream tree.
// Called by runRoutingEngineRegression() for 8.148_moving_finishes_only_site_before_displacing_downstream_tree.
} // namespace routing_engines
