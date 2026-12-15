#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
static void checkRoutedTree(int count, bool second_position, bool nested)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(12, 10);
    constexpr Coord source{1, 5}, original{7, 5}, first{3, 5}, second{6, 5};
    constexpr Coord driver_site{5, 2}, spare{4, 2}, branch{5, 3};
    auto &trigger_driver = mesh.cell(source, "trigger_driver", {{"O", true}}, true);
    trigger_driver.outline.fixed = true;
    auto &driver = mesh.cell(driver_site, "tree_driver", {{"O", true}}, true);
    auto &sink = mesh.cell(original, "sink", {{"I0", false}, {"I1", false}}, true);
    auto &trigger_net = mesh.net(trigger_driver, "O", sink, "I0", "trigger");
    auto trigger = mesh.task(trigger_net, trigger_driver, sink);
    auto &tree_net = mesh.net(driver, "O", sink, "I1", "tree");
    auto input = mesh.task(tree_net, driver, sink, "I1");
    mesh.packable(first);
    mesh.packable(spare);
    mesh.line({source, first});
    if (second_position)
    {
        mesh.packable(second);
        mesh.line({source, second});
    }

    Route first_input{mesh.jump(spare, first, output_local, 91, 1, true)};
    mesh.ground(first_input, first, 91, secondary_local);
    Route second_input{mesh.jump(driver_site, second, output_local, 92, 1, true)};
    mesh.ground(second_input, second, 92, secondary_local);
    Route root{mesh.pin(driver_site, output_local, true),
               mesh.jump(driver_site, branch, output_local, landing_node, 0, true)};
    mesh.jump(spare, branch, output_local, landing_node, 1, true);

    std::vector<Task> siblings;
    std::vector<Route> branches;
    for (int n = 0; n < count; ++n)
    {
        const Coord at{6 + n % 4, n / 4};
        auto &load = mesh.cell(at, "load" + std::to_string(n), {{"I0", false}});
        load.outline.fixed = true;
        mesh.net(driver, "O", load, "I0", "tree");
        siblings.push_back(mesh.task(tree_net, driver, load));
        Route tail{mesh.jump(branch, at, landing_node)};
        mesh.ground(tail, at, landing_node);
        branches.push_back(std::move(tail));
    }
    mesh.finalize();
    auto &router = mesh.router;
    for (size_t i = 0; i < siblings.size(); ++i)
    {
        auto path = root;
        auto &tail = branches[i];
        if (!i)
        {
            path.insert(path.end(), tail.begin(), tail.end());
            mesh.store(siblings[i], path);
            continue;
        }
        for (auto &wire : path)
        {
            wire.shared = true;
            wire.owns_landing = false;
        }
        auto &load = *siblings[i].to;
        tail.front().pos = ROUTE_POS_FORK;
        tail.front().owns_dst = false;
        require(pnr::commitPreparedRoute(tail), "cannot lease tree branch " + std::to_string(i));
        fillTilePinEndpoint(tail.back(), load, "I0", TILE_PIN_INPUT);
        path.insert(path.end(), tail.begin(), tail.end());
        load.wires.push_back(std::move(path));
        const auto binding = attachNetRoute(tree_net, load, 0, &driver, &load,
                                            "O", "I0", siblings[i].net_name);
        registerNetRouteTiles(tree_net, load.wires.front(), binding);
    }
    mesh.audit();
    startMovingStageTimers(router);
    router.moving_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    if (nested)
        router.moving_input_cells.insert(&trigger_driver);
    std::string reason;
    const bool connected = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(connected && !router.routeStageSearchCancelled(), reason);
    const bool preserve = second_position && (nested || count == 16);
    require(sink.coord == (preserve ? second : first), "wrong sink position");
    require(driver.coord == (preserve ? driver_site : spare), "wrong tree driver position");
    require(router.routeTaskIsComplete(trigger) && router.routeTaskIsComplete(input), "incomplete moved input");
    for (const auto &sibling : siblings)
        require(router.routeTaskIsComplete(sibling), "disconnected tree output");
    mesh.audit();
}
// Check the preferred alternate site and the necessary driver relocation when no such site exists.
// Called by case8121().

void case8121()
{
    checkRoutedTree(2, true, false);
    checkRoutedTree(2, true, true);
    checkRoutedTree(2, false, true);
    checkRoutedTree(16, true, false);
    checkRoutedTree(16, false, false);
}
// Exercise Moving with an existing tree and one or two reachable sink positions.
// Called by runRoutingEngineRegression() for 8.121_moving_tries_another_position_before_displacing_large_tree.
} // namespace routing_engines
