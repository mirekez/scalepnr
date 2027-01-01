#include "Mesh.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"
#include "RouteMoving.h"
#include "on_return.h"

#include <utility>

namespace routing_engines
{
// Check both outcomes of the sink placement trace with an incident output.
// Called by case7112() with and without a fixed route from the later site.
// Each position exposes its own Takeoff and is observed before any downstream placement changes.
static void checkSinkPlacementPasses(bool placed_output)
{
    using pnr::route_detail::RouteTaskObserver;
    Mesh mesh;
    constexpr Coord source_tile{0, 3}, original{9, 3}, first{3, 3}, second{6, 3};
    constexpr Coord old_child{9, 6}, new_child{3, 5};
    auto &source = mesh.cell(source_tile, "source", {{"O", true}}, true);
    auto &sink = mesh.cell(original, "sink", {{"I0", false}, {"O", true}}, true);
    auto &child = mesh.cell(old_child, "child", {{"I0", false}}, true);
    source.outline.fixed = true;
    mesh.packable(first);
    mesh.packable(second);
    mesh.packable(new_child);

    auto &trigger_net = mesh.net(source, "O", sink, "I0", "trigger");
    auto &output_net = mesh.net(sink, "O", child, "I0", "output");
    auto trigger = mesh.task(trigger_net, source, sink);
    auto output = mesh.task(output_net, sink, child);
    mesh.line({source_tile, first, second});
    mesh.line({source_tile, first});
    mesh.line({first, new_child}, output_local, input_local, 1);
    mesh.line({second, placed_output ? old_child : Coord{8, 7}}, output_local, input_local, 1);
    mesh.store(output, mesh.line({original, old_child}));
    mesh.finalize();

    std::vector<Coord> fixed_probes, child_moves;
    // Record where the incident output is attempted and where its sink may move.
    // Called by TaskCongestionDiagnostic on entry to the corresponding route operation.
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (!entering || task.net != &output_net)
            return;
        if (operation == "routeNetTask")
            fixed_probes.push_back(sink.coord);
        if (operation == "moveSinkAndReconnect")
            child_moves.push_back(sink.coord);
    };
    const RouteTaskObserver::Callback callback(observe);
    const auto previous = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = previous; });

    auto &router = mesh.router;
    router.moving_stage = true;
    startMovingStageTimers(router);
    std::string reason;
    const bool complete = router.moveUnfinishedDestination(trigger, nullptr, &reason, false);
    require(complete && !router.routeStageSearchCancelled(), reason);
    require(!fixed_probes.empty() && fixed_probes.front() == first &&
                std::ranges::find(fixed_probes, second) != fixed_probes.end(),
            "the held output must be attempted at both parent sites");
    if (placed_output)
        require(sink.coord == second && child.coord == old_child && child_moves.empty(),
                "a later position can route to the existing downstream sink");
    else
        require(sink.coord == first && child.coord == new_child && child_moves == std::vector{first},
                "the second trace must revisit the first site to move its downstream sink");
    require(router.routeTaskIsComplete(trigger) && router.routeTaskIsComplete(output),
            "both the trigger and the output must be complete");
    mesh.audit();
}

// Bound site selection and the fixed retrace across nineteen starts on a retained trunk.
// Called by case7112() for a site near the driver and a site reached from the last start.
static void checkPreferredSiteWork(bool distant_site)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(30, 22);
    constexpr Coord driver{1, 1}, original{27, 9}, load{27, 10}, sibling{1, 20};
    const Coord site{distant_site ? 16 : 2, 9};
    auto &source = mesh.cell(driver, "source", {{"O", true}}, true);
    auto &sink = mesh.cell(original, "sink", {{"I0", false}, {"O", true}}, true);
    auto &child = mesh.cell(load, "child", {{"I0", false}}, true);
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}}, true);
    source.outline.fixed = child.outline.fixed = other.outline.fixed = true;
    mesh.packable(site);
    auto &net = mesh.net(source, "O", sink, "I0", "trigger");
    mesh.net(source, "O", other, "I0", "trigger");
    auto &output_net = mesh.net(sink, "O", child, "I0", "output");
    auto trigger = mesh.task(net, source, sink);
    trigger.fanout = true;
    auto output = mesh.task(output_net, sink, child);
    auto retained = mesh.task(net, source, other);
    Route trunk{mesh.pin(driver, output_local, true)};
    for (int y = 2; y <= sibling.y; ++y)
    {
        trunk.push_back(mesh.jump({1, y - 1}, {1, y}, y == 2 ? output_local : anchor_node,
                                  anchor_node, 0, y == 2));
        if (distant_site && y == sibling.y)
            continue;
        mesh.jump({1, y}, {2, y}, anchor_node, 90);
        mesh.jump({1, y}, {2, y}, anchor_node, 91, 1);
        for (int x = 2; x < 14; ++x)
            for (int entry : {90, 91})
            {
                mesh.jump({x, y}, {x + 1, y}, entry, 90);
                mesh.jump({x, y}, {x + 1, y}, entry, 91, 1);
            }
    }
    mesh.ground(trunk, sibling, anchor_node);
    if (distant_site)
    {
        // Only the last of the nineteen ranked starts reaches the packable site.
        Coord at = sibling;
        for (int n = 1; n <= 10; ++n)
        {
            const Coord next{1 + n, 20 - n};
            mesh.jump(at, next, n == 1 ? anchor_node : 92, 92, 2);
            at = next;
        }
        mesh.jump(at, site, 92, 92, 2);
        mesh.line({site, {20, 9}, load}, output_local, input_local, 3);
    }
    else
    {
        mesh.jump({1, 9}, site, anchor_node, 92, 2);
        mesh.line({site, {8, 9}, {14, 9}, {20, 9}, load}, output_local, input_local, 3);
    }
    mesh.arc(site, CB_NODE_DST, 92, CB_NODE_LOCAL, input_local);
    mesh.store(output, mesh.line({original, load}));
    mesh.finalize();
    mesh.store(retained, trunk);
    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    startMovingStageTimers(router);
    std::string reason;
    const auto before = work(Engine::moving_destination);
    require(router.moveUnfinishedDestination(trigger, nullptr, &reason, false), reason);
    const auto spent = work(Engine::moving_destination) - before;
    require(sink.coord == site && router.routeTaskIsComplete(trigger) && router.routeTaskIsComplete(output),
            "the placement must connect both ends at the only usable site");
    expectPath(mesh.route(retained), trunk);
    require(spent <= moving_trace_budget + full_search_states_per_hop,
            "preferred placement consumed " + std::to_string(spent) + " states across the retained branches");
    mesh.audit();
}

// Force the held sink pass to exhaust its only placement on an unreachable second input.
// Called by case7112() with and without a usable new site for the triggering driver.
static void checkFanoutDriverBeforeChild(bool driver_can_move)
{
    using namespace pnr::route_detail;
    Mesh mesh(20, 10);
    constexpr Coord old_driver{16, 6}, new_driver{5, 4}, sibling{10, 8};
    constexpr Coord original{3, 4}, new_sink{13, 6}, old_child{8, 2}, new_child{13, 2};
    auto &driver = mesh.cell(old_driver, "driver", {{"O", true}}, true);
    auto &stable = mesh.cell(sibling, "sibling", {{"I0", false}}, true);
    stable.outline.fixed = true;
    auto &sink = mesh.cell(original, "sink", {{"I0", false}, {"I1", false}}, true);
    auto &child = mesh.cell(old_child, "other_source", {{"O", true}}, true);
    mesh.packable(new_driver);
    mesh.packable(new_sink);
    mesh.packable(new_child);
    auto &net = mesh.net(driver, "O", stable, "I0", "trigger");
    mesh.net(driver, "O", sink, "I0", "trigger");
    auto seed = mesh.task(net, driver, stable);
    auto trigger = mesh.task(net, driver, sink);
    trigger.fanout = true;
    auto &other_net = mesh.net(child, "O", sink, "I1", "other_input");
    auto other = mesh.task(other_net, child, sink, "I1");
    const auto retained = mesh.line({old_driver, sibling}, output_local, input_local, 1);
    mesh.store(seed, retained);
    const auto moved_trigger = mesh.line({new_driver, original});
    const auto moved_seed = mesh.line({new_driver, driver_can_move ? sibling : Coord{10, 7}},
                                      output_local, input_local, 1);
    const auto sink_trigger = mesh.line({old_driver, new_sink});
    Route held_input{mesh.pin(old_child, output_local, true),
                     mesh.jump(old_child, original, output_local, 45, 2, true)};
    mesh.ground(held_input, original, 45, secondary_local);
    mesh.store(other, held_input);
    Route child_input{mesh.pin(new_child, output_local, true),
                     mesh.jump(new_child, new_sink, output_local, 45, 2, true)};
    mesh.ground(child_input, new_sink, 45, secondary_local);
    mesh.finalize();

    const auto limit = std::exchange(moving_depth_limit, 1);
    const on_return restore_limit([&] { moving_depth_limit = limit; });
    std::vector<rtl::Inst *> drivers;
    // Record which driver was tried first after the held sink failed on its other input.
    // Called by TaskCongestionDiagnostic on entry to each driver search.
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (entering && operation == "routeWithDriverMoving")
            drivers.push_back(task.from);
    };
    const RouteTaskObserver::Callback callback(observe);
    const auto previous = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = previous; });
    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    startMovingStageTimers(router);
    require(router.routeTaskOrFail(trigger, "Moving destinations", true, true),
            "the Fanout must finish after the held sink rejects its other input");
    require(!drivers.empty() && drivers.front() == &driver, "move the triggering driver before the child");
    require(driver.coord == (driver_can_move ? new_driver : old_driver) &&
            sink.coord == (driver_can_move ? original : new_sink) &&
            child.coord == (driver_can_move ? old_child : new_child), "wrong Fanout endpoints moved");
    expectPath(mesh.route(seed), driver_can_move ? moved_seed : retained);
    expectPath(mesh.route(trigger), driver_can_move ? moved_trigger : sink_trigger);
    expectPath(mesh.route(other), driver_can_move ? held_input : child_input);
    mesh.audit();
}

// Check the order of the held and recursive sink placement passes.
// Called by runRoutingEngineRegression() for 7.112_moving_sink_restarts_placement_search.
void case7112()
{
    checkFanoutDriverBeforeChild(true);
    checkFanoutDriverBeforeChild(false);
    checkSinkPlacementPasses(true);
    checkSinkPlacementPasses(false);
    checkPreferredSiteWork(false);
    checkPreferredSiteWork(true);
}
} // namespace routing_engines
