#include "Mesh.h"
#include "MovingLimits.h"
#include "RouteFork.h"
#include "RouteTaskObserver.h"
#include "on_return.h"

#include <optional>
#include <set>
#include <utility>

namespace routing_engines
{
// Check a sink whose two fixed drivers are grouped far from its routed output.
// Called by case7123() with the nearby placement available and unavailable.
static void checkInputGroup(bool nearby_capacity, bool fanout)
{
    Mesh mesh(24, 10);
    constexpr Coord first{1, 4}, second{2, 6}, original{21, 4}, load{21, 5};
    constexpr Coord nearby{3, 4}, halfway{12, 4};
    const Coord source = fanout ? Coord{1, 3} : first;
    auto &driver = mesh.cell(source, "driver", {{"O", true}}, true);
    auto &other = mesh.cell(second, "other", {{"O", true}}, true);
    auto &sink = mesh.cell(original, "sink", {{"I0", false}, {"I1", false}, {"O", true}}, true);
    auto &child = mesh.cell(load, "child", {{"I0", false}}, true);
    driver.outline.fixed = other.outline.fixed = child.outline.fixed = true;
    if (nearby_capacity)
        mesh.packable(nearby);
    mesh.packable(halfway);

    auto &trigger_net = mesh.net(driver, "O", sink, "I0", "trigger");
    auto &second_net = mesh.net(other, "O", sink, "I1", "second");
    auto &output_net = mesh.net(sink, "O", child, "I0", "output");
    auto trigger = mesh.task(trigger_net, driver, sink);
    auto input = mesh.task(second_net, other, sink, "I1");
    auto output = mesh.task(output_net, sink, child);
    std::optional<Task> sibling;
    Route retained;
    if (fanout)
    {
        trigger.fanout = true;
        auto &stable = mesh.cell({1, 5}, "stable", {{"I0", false}});
        stable.outline.fixed = true;
        mesh.net(driver, "O", stable, "I0", "trigger");
        sibling = mesh.task(trigger_net, driver, stable);
        retained = mesh.line({source, first, stable.coord});
    }

    const auto short_path = fanout ? mesh.line({source, first, nearby}) : mesh.line({first, nearby});
    const auto long_path = fanout ? mesh.line({source, first, {7, 4}, halfway})
                                  : mesh.line({first, {7, 4}, halfway});
    mesh.jump(second, nearby, output_local, 45, 1, true);
    mesh.arc(nearby, fpga::CB_NODE_DST, 45, fpga::CB_NODE_LOCAL, secondary_local);
    mesh.jump(second, {7, 6}, output_local, 45, 1, true);
    mesh.jump({7, 6}, halfway, 45, 45, 1);
    mesh.arc(halfway, fpga::CB_NODE_DST, 45, fpga::CB_NODE_LOCAL, secondary_local);
    mesh.line({nearby, {9, 4}, {15, 4}, load}, output_local, input_local, 2);
    mesh.line({halfway, {18, 4}, load}, output_local, input_local, 2);
    mesh.store(output, mesh.line({original, load}));
    mesh.finalize();

    auto &router = mesh.router;
    if (sibling)
        mesh.store(*sibling, retained);
    router.moving_stage = true;
    router.moving_trunks_stage = !fanout;
    router.route_progress_stage = fanout ? pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX
                                         : pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
    startMovingStageTimers(router);
    std::string reason;
    const bool complete = fanout ? router.routeWithSinkMoving(trigger, nullptr, &reason, false)
                                 : router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(complete, reason);
    if (sibling)
        expectPath(mesh.route(*sibling), retained);
    require(sink.coord == (nearby_capacity ? nearby : halfway),
            "Moving must prefer the distant input group and keep the old-site fallback");
    require(router.routeTaskIsComplete(trigger) && router.routeTaskIsComplete(input) &&
                router.routeTaskIsComplete(output), "both inputs and the output must be routed");
    expectPath(mesh.route(trigger), nearby_capacity ? short_path : long_path);
    mesh.audit();
}

// Check how the placement search reaches a movable load or a shared output fork.
// Called by case7123() for a movable load, a nearby fork and a distant fork.
static void checkOutputPlacement(bool shared_output, bool distant_fork = false)
{
    using pnr::route_detail::RouteTaskObserver;
    Mesh mesh(16, distant_fork ? 12 : 9);
    const Coord original = distant_fork ? Coord{6, 8} : Coord{14, 4};
    constexpr Coord load{14, 5}, new_load{7, 8}, fork{13, 4};
    const Coord branch = shared_output ? Coord{2, 3} : Coord{0, 4};
    const Coord solution = shared_output ? Coord{9, 4} : Coord{7, 4};
    auto &driver = mesh.cell({1, 3}, "driver", {{"O", true}}, true);
    auto &other = mesh.cell({2, 4}, "other", {{"O", true}}, true);
    auto &stable = mesh.cell({1, 5}, "stable", {{"I0", false}});
    auto &sink = mesh.cell(original, "sink", {{"I0", false}, {"I1", false}, {"O", true}}, true);
    auto &child = mesh.cell(load, "child", {{"I0", false}}, true);
    driver.outline.fixed = other.outline.fixed = stable.outline.fixed = true;
    auto &trigger_net = mesh.net(driver, "O", sink, "I0", "trigger");
    mesh.net(driver, "O", stable, "I0", "trigger");
    auto &second_net = mesh.net(other, "O", sink, "I1", "second");
    auto &output_net = mesh.net(sink, "O", child, "I0", "output");
    auto trigger = mesh.task(trigger_net, driver, sink);
    trigger.fanout = true;
    auto sibling = mesh.task(trigger_net, driver, stable);
    auto input = mesh.task(second_net, other, sink, "I1");
    auto output = mesh.task(output_net, sink, child);
    const auto retained = mesh.line({driver.coord, branch, stable.coord});

    // The input group contains enough packable sites to use every placement trial.
    std::optional<Task> second_load;
    if (shared_output)
    {
        auto &other_load = mesh.cell({13, 6}, "other_load", {{"I0", false}});
        child.outline.fixed = other_load.outline.fixed = true;
        mesh.net(sink, "O", other_load, "I0", "output");
        second_load = mesh.task(output_net, sink, other_load);
        Route tail{mesh.jump(fork, other_load.coord, anchor_node)};
        tail.front().pos = pnr::route_detail::ROUTE_POS_FORK;
        tail.front().owns_dst = false;
        mesh.ground(tail, other_load.coord, anchor_node);
        mesh.store(output, mesh.line({original, fork, load}));
        mesh.store(*second_load, tail);
        auto &branch_route = other_load.wires.front();
        branch_route.insert(branch_route.begin(), fpga::forkAfter(mesh.route(output)[1]));
        mesh.packable(solution);
        mesh.jump(branch, solution, anchor_node);
        mesh.arc(solution, fpga::CB_NODE_DST, anchor_node, fpga::CB_NODE_LOCAL, input_local);
        mesh.jump(other.coord, solution, output_local, 45, 1, true);
        mesh.arc(solution, fpga::CB_NODE_DST, 45, fpga::CB_NODE_LOCAL, secondary_local);
        mesh.jump(solution, fork, output_local, anchor_node, 2, true);
    }

    else
    {
        mesh.packable(new_load);
        mesh.line({solution, new_load}, output_local, input_local, 2);
        mesh.store(output, mesh.line({original, load}));
    }

    // With a distant fork, both passes can spend all their trials closer to the old sink.
    for (int x = distant_fork ? 3 : 4; x <= 7; ++x)
        for (int y = distant_fork ? 4 : 2; y <= (distant_fork ? 10 : 5); ++y)
        {
            const Coord site{x, y};
            if (site == Coord{4, 5} || site == original)
                continue;
            mesh.packable(site);
            mesh.jump(branch, site, anchor_node);
            mesh.arc(site, fpga::CB_NODE_DST, anchor_node, fpga::CB_NODE_LOCAL, input_local);
            // One trial reaches the output fork but its second Landing has no path from the driver.
            // This gives the child pass an input to reconnect, just as in the captured Fanout.
            const bool isolated_input = distant_fork && site == Coord{7, 9};
            mesh.jump(isolated_input ? Coord{8, 9} : other.coord, site, output_local, 45, 1, true);
            mesh.arc(site, fpga::CB_NODE_DST, 45, fpga::CB_NODE_LOCAL, secondary_local);
            if (isolated_input)
                mesh.jump(site, fork, output_local, anchor_node, 2, true);
            else if (site != solution)
                mesh.jump(site, {x, distant_fork ? 11 : 8}, output_local, 50 + y, 2, true);
        }

    mesh.finalize();
    mesh.store(sibling, retained);
    mesh.audit();

    std::set<std::pair<int, int>> probed_sites;
    std::vector<Coord> child_moves;
    // Distinguish attempts to reach the fixed load from attempts to relocate it.
    // Called by TaskCongestionDiagnostic when routing the output.
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (!entering || task.net != &output_net)
            return;
        if (operation == "routeNetTask" && child_moves.empty())
            probed_sites.emplace(sink.coord.x, sink.coord.y);
        if (operation == "moveSinkAndReconnect")
            child_moves.push_back(sink.coord);
    };
    const RouteTaskObserver::Callback callback(observe);
    const auto previous = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = previous; });

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    startMovingStageTimers(router);
    std::string reason;
    const bool complete = router.routeWithSinkMoving(trigger, nullptr, &reason, false);
    require(complete && !router.routeStageSearchCancelled(), reason);
    require(sink.coord == solution, "unexpected sink position");
    require(router.routeTaskIsComplete(trigger) && router.routeTaskIsComplete(input) &&
                router.routeTaskIsComplete(output), "both inputs and the output must be routed");
    expectPath(mesh.route(sibling), retained);
    mesh.audit();
    if (second_load)
    {
        require(child_moves.empty() && child.coord == load && router.routeTaskIsComplete(*second_load),
                "the routed output fork must keep both loads connected without moving them");
        const auto &branch_route = mesh.route(*second_load);
        require(branch_route.front().type == fpga::Wire::WIRE_FORK && branch_route.front().to == fork,
                "the second load must still share the original fork");
        return;
    }

    require(probed_sites.size() == 15, "all 15 sites must reach the fixed output check before moving the load");
    require(child.coord == new_load, "unexpected load position");
    require(child_moves == std::vector{solution},
            "expected one recursive load move at (7,4), observed " + std::to_string(child_moves.size()));
}

// Check input proximity, recursive load moves and placement after output failures.
// Called by runRoutingEngineRegression() for 7.123_moving_prefers_distant_input_group.
void case7123()
{
    checkInputGroup(true, false);
    checkInputGroup(false, false);
    checkInputGroup(true, true);
    checkInputGroup(false, true);
    checkOutputPlacement(false);
    checkOutputPlacement(true);
    checkOutputPlacement(true, true);
}
} // namespace routing_engines
