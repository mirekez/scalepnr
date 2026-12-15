#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
enum class DriverInputs { none, single, independent, shared };

static void checkRoutedTree(int count, bool second_position, bool nested,
                            DriverInputs inputs = DriverInputs::none,
                            bool moving_trunks = false, int downstream_loads = 0)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(12, 10);
    constexpr Coord source{1, 5}, original{7, 5}, first{3, 5}, second{6, 5};
    constexpr Coord driver_site{5, 2}, spare{4, 2}, branch{5, 3};
    auto &trigger_driver = mesh.cell(source, "trigger_driver", {{"O", true}}, true);
    trigger_driver.outline.fixed = true;
    const bool routed_inputs = inputs != DriverInputs::none;
    auto &driver = routed_inputs
        ? mesh.cell(driver_site, "tree_driver", {{"I0", false}, {"I1", false}, {"O", true}}, true)
        : mesh.cell(driver_site, "tree_driver", {{"O", true}}, true);
    auto &sink = mesh.cell(moving_trunks ? Coord{3, 6} : original, "sink", {{"I0", false}, {"I1", false}}, true);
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
        const bool feeds_tree = !n && downstream_loads;
        auto &load = feeds_tree
            ? mesh.cell(at, "downstream", {{"I0", false}, {"O", true}}, true)
            : mesh.cell(at, "load" + std::to_string(n), {{"I0", false}});
        load.outline.fixed = !feeds_tree;
        if (feeds_tree)
            for (int child = 0; child < downstream_loads; ++child)
            {
                auto &leaf = mesh.cell({child % 8, 8 + child / 8}, "leaf" + std::to_string(child),
                                       {{"I0", false}});
                mesh.net(load, "O", leaf, "I0", "downstream_signal");
            }
        mesh.net(driver, "O", load, "I0", "tree");
        siblings.push_back(mesh.task(tree_net, driver, load));
        Route tail{mesh.jump(branch, at, landing_node)};
        mesh.ground(tail, at, landing_node);
        branches.push_back(std::move(tail));
    }
    std::vector<std::pair<Task, Route>> incoming;
    if (inputs == DriverInputs::shared)
    {
        mesh.net(trigger_driver, "O", driver, "I0", "trigger");
        incoming.emplace_back(mesh.task(trigger_net, trigger_driver, driver),
                              mesh.line({source, driver_site}, output_local, input_local, 2));
        mesh.line({source, spare}, output_local, input_local, 3);
        trigger.fanout = true;
    }
    else if (routed_inputs)
    {
        const int input_count = inputs == DriverInputs::single ? 1 : 2;
        for (int pin = 0; pin < input_count; ++pin)
        {
            const Coord at{2, 1 + pin};
            const auto name = "upstream" + std::to_string(pin);
            auto &upstream = mesh.cell(at, name, {{"O", true}}, true);
            upstream.outline.fixed = true;
            const auto port = pin ? "I1" : "I0";
            auto &signal = mesh.net(upstream, "O", driver, port, name);
            const int local = pin ? secondary_local : input_local;
            Route current{mesh.pin(at, output_local, true),
                          mesh.jump(at, driver_site, output_local, 60 + pin, 0, true)};
            mesh.ground(current, driver_site, 60 + pin, local);
            incoming.emplace_back(mesh.task(signal, upstream, driver, port), std::move(current));
            Route alternate{mesh.jump(at, spare, output_local, 60 + pin, 1, true)};
            mesh.ground(alternate, spare, 60 + pin, local);
        }
    }
    mesh.finalize();
    for (const auto &[task, path] : incoming)
        mesh.store(task, path);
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
    router.moving_trunks_stage = moving_trunks;
    router.route_progress_stage = moving_trunks ? pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX
                                               : pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    if (nested)
        router.moving_input_cells.insert(&trigger_driver);
    std::string reason;
    const bool connected = moving_trunks ? router.routeWithDriverMoving(trigger, nullptr, &reason)
                                         : router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(connected && !router.routeStageSearchCancelled(), reason);
    const bool preserve_input = count == 1
        ? moving_trunks && inputs == DriverInputs::independent
        : routed_inputs && (moving_trunks || inputs != DriverInputs::single);
    const bool preserve = second_position && (nested || count == 16 || downstream_loads == 16 ||
                                              (!moving_trunks && count > 2) || preserve_input);
    require(sink.coord == (preserve ? second : first), "wrong sink position");
    require(driver.coord == (preserve ? driver_site : spare), "wrong tree driver position");
    require(router.routeTaskIsComplete(trigger) && router.routeTaskIsComplete(input), "incomplete moved input");
    for (const auto &sibling : siblings)
        require(router.routeTaskIsComplete(sibling), "disconnected tree output");
    for (const auto &[task, path] : incoming)
        require(router.routeTaskIsComplete(task), "disconnected tree driver input");
    mesh.audit();
}
// Compare the displaced input and output routes for each candidate placement.
// Called by case8121().
// Each load has separate route storage, ownership and completion checks.

void case8121()
{
    checkRoutedTree(1, true, false, DriverInputs::single, true);
    checkRoutedTree(1, true, false, DriverInputs::independent, true);
    checkRoutedTree(1, false, false, DriverInputs::independent, true);
    checkRoutedTree(1, true, false, DriverInputs::independent, false);
    checkRoutedTree(2, true, false);
    checkRoutedTree(3, true, false);
    checkRoutedTree(3, false, false);
    checkRoutedTree(3, true, false, DriverInputs::none, true);
    checkRoutedTree(2, true, false, DriverInputs::none, false, 15);
    checkRoutedTree(2, true, false, DriverInputs::none, false, 16);
    checkRoutedTree(2, false, false, DriverInputs::none, false, 16);
    checkRoutedTree(2, true, false, DriverInputs::single);
    checkRoutedTree(2, true, false, DriverInputs::single, true);
    checkRoutedTree(2, false, false, DriverInputs::single, true);
    checkRoutedTree(2, true, false, DriverInputs::shared);
    checkRoutedTree(2, true, false, DriverInputs::independent);
    checkRoutedTree(2, false, false, DriverInputs::independent);
    checkRoutedTree(2, true, true);
    checkRoutedTree(2, false, true);
    checkRoutedTree(16, true, false);
    checkRoutedTree(16, false, false);
    checkRoutedTree(16, true, false, DriverInputs::none, true);
    checkRoutedTree(16, false, false, DriverInputs::none, true);
}
// Test when to preserve one or more branches and when the only viable placement must move the driver.
// Called by runRoutingEngineRegression() for 8.121_moving_tries_another_position_before_displacing_large_tree.
} // namespace routing_engines
