#include "RouteMoving.h"
#include "Mesh.h"
#include "on_return.h"

#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <sstream>

namespace routing_engines
{

static void checkRejectedReplacement(bool same_placement, bool original_landing = false,
                                     std::optional<int> depth_limit = std::nullopt)
{
    using namespace fpga;
    Mesh mesh;
    const Coord old{1, 4}, first{3, 4}, sink{8, 4};
    const Coord second = same_placement ? first : Coord{3, 6};
    const Coord first_anchor{5, 4}, second_anchor{5, 6};
    auto &driver = mesh.cell(old, "driver", {{"O", true}}, true);
    auto &load = mesh.cell(sink, "receiver", {{"I0", false}});
    load.outline.fixed = true;
    mesh.packable(first);
    if (!same_placement)
        mesh.packable(second);
    auto &net = mesh.net(driver, "O", load, "I0", "needs_takeoff");
    auto task = mesh.task(net, driver, load);
    const auto rejected = mesh.line({first, first_anchor, sink});
    constexpr int replacement_landing = 84;
    Route expected;
    if (original_landing)
    {
        expected = {mesh.pin(second, output_local, true),
                    mesh.jump(second, second_anchor, output_local, anchor_node, 1, true),
                    mesh.jump(second_anchor, sink, anchor_node, replacement_landing, 1)};
        mesh.ground(expected, sink, replacement_landing);
    }
    else
        expected = mesh.line({second, second_anchor, sink}, output_local, input_local, 1);

    auto &first_driver = mesh.cell({1, 2}, "first_transit_driver", {{"O", true}});
    auto &first_sink = mesh.cell({7, 2}, "first_transit_sink", {{"I0", false}});
    auto &first_net = mesh.net(first_driver, "O", first_sink, "I0", "immovable_transit");
    const auto first_task = mesh.task(first_net, first_driver, first_sink);
    Route first_path{mesh.pin(first_driver.coord, output_local, true),
                     mesh.jump(first_driver.coord, first, output_local, 70, 7, true),
                     mesh.jump(first, first_anchor, 70, rejected[1].dst, 0),
                     mesh.jump(first_anchor, first_sink.coord, rejected[1].dst, 71, 7)};
    mesh.ground(first_path, first_sink.coord, 71);

    auto &second_driver = mesh.cell({1, 8}, "second_transit_driver", {{"O", true}});
    auto &second_sink = mesh.cell({7, 8}, "second_transit_sink", {{"I0", false}});
    auto &second_net = mesh.net(second_driver, "O", second_sink, "I0", "replaceable_transit");
    const auto second_task = mesh.task(second_net, second_driver, second_sink);
    Route second_path{mesh.pin(second_driver.coord, output_local, true)};
    if (original_landing)
    {
        second_path.push_back(mesh.jump(second_driver.coord, second_anchor, output_local, 72, 7, true));
        second_path.push_back(mesh.jump(second_anchor, sink, 72, replacement_landing, 1));
        second_path.push_back(mesh.jump(sink, second_sink.coord, replacement_landing, 73, 7));
    }
    else
    {
        second_path.push_back(mesh.jump(second_driver.coord, second, output_local, 72, 7, true));
        second_path.push_back(mesh.jump(second, second_anchor, 72, expected[1].dst, 1));
        second_path.push_back(mesh.jump(second_anchor, second_sink.coord, expected[1].dst, 73, 7));
    }
    mesh.ground(second_path, second_sink.coord, 73);
    Route replacement{second_path[0], second_path[1],
                      mesh.jump(second_path[1].to, second_sink.coord, 72, 73, 8)};
    replacement.insert(replacement.end(), second_path.end() - 2, second_path.end());

    std::optional<Task> original_owner;
    std::optional<Task> sibling;
    Route original_route;
    Route original_sibling, moved_sibling;
    if (original_landing)
    {
        constexpr Coord owner_driver{7, 3}, owner_sink{8, 7};
        constexpr int occupied_dst = 82, owner_sink_dst = 83;
        auto &landing_driver = mesh.cell(owner_driver, "landing_driver", {{"O", true}});
        auto &landing_sink = mesh.cell(owner_sink, "landing_sink", {{"I0", false}});
        auto &landing_net = mesh.net(landing_driver, "O", landing_sink, "I0", "landing_owner");
        original_owner = mesh.task(landing_net, landing_driver, landing_sink);
        original_route = {mesh.pin(owner_driver, output_local, true),
                          mesh.jump(owner_driver, sink, output_local, occupied_dst, 2, true),
                          mesh.jump(sink, owner_sink, occupied_dst, owner_sink_dst, 2)};
        mesh.ground(original_route, owner_sink, owner_sink_dst);
        mesh.jump(old, sink, output_local, occupied_dst, 2, true);
        mesh.arc(sink, CB_NODE_DST, occupied_dst, CB_NODE_LOCAL, input_local);

        constexpr Coord sibling_site{3, 2};
        auto &sibling_sink = mesh.cell(sibling_site, "sibling_sink", {{"I0", false}});
        mesh.net(driver, "O", sibling_sink, "I0", "needs_takeoff");
        sibling = mesh.task(net, driver, sibling_sink);
        original_sibling = mesh.line({old, sibling_site});
        moved_sibling = mesh.line({second, sibling_site});
    }
    mesh.finalize();
    mesh.store(first_task, first_path);
    mesh.store(second_task, second_path);
    if (original_owner)
    {
        mesh.store(*original_owner, original_route);
        mesh.store(*sibling, original_sibling);
    }

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    auto &limit = pnr::route_detail::moving_depth_limit;
    const auto saved_limit = limit;
    const on_return restore_limit([&] { limit = saved_limit; });
    if (depth_limit)
        limit = *depth_limit;
    std::string reason;
    pnr::RouteDesign::MovingConnectionFailure parent;
    std::ostringstream profile;
    bool complete;
    if (same_placement)
        complete = router.routeWithDriverMoving(task, nullptr, &reason, nullptr, nullptr, nullptr, &parent);
    else
    {
        const char *previous = std::getenv("SCALEPNR_PROFILE_TASK_NET");
        const auto previous_filter = previous ? std::optional<std::string>{previous} : std::nullopt;
        auto *previous_stream = std::cout.rdbuf(profile.rdbuf());
        const on_return restore{[&]
        {
            std::cout.rdbuf(previous_stream);
            if (previous_filter)
                setenv("SCALEPNR_PROFILE_TASK_NET", previous_filter->c_str(), 1);
            else
                unsetenv("SCALEPNR_PROFILE_TASK_NET");
        }};
        setenv("SCALEPNR_PROFILE_TASK_NET", task.net_name.c_str(), 1);
        complete = router.moveUnfinishedTrunk(task, nullptr, &reason);
    }
    if (depth_limit == 1)
    {
        const auto trace = profile.str();
        require(trace.contains("MOVING_DRIVER_SITE ") &&
                    trace.find("MOVING_DRIVER_SITE ") == trace.rfind("MOVING_DRIVER_SITE "),
                "a depth of one must allow exactly one driver placement");
        require(!complete && driver.coord == old && load.coord == sink &&
                    !router.routeTaskIsComplete(task) && router.pending_route_todo.empty(),
                "a rejected driver placement retained work or tried a second site");
        expectPath(mesh.route(first_task), first_path);
        expectPath(mesh.route(second_task), second_path);
        mesh.audit();
        return;
    }
    require(complete, reason);
    require(driver.coord == second && load.coord == sink && router.routeTaskIsComplete(task),
            "Moving Trunks did not continue to the available driver placement");
    if (same_placement)
        require(driver.pos == 3, "a replacement refusal displaced a driver that had another path in the same slot");
    else if (!original_landing)
    {
        constexpr std::string_view count = "scan_work_left=";
        std::vector<size_t> remaining;
        std::istringstream lines(profile.str());
        for (std::string line; std::getline(lines, line);)
        {
            if (!line.starts_with("MOVING_TRUNK_TRACE ") ||
                !line.contains(" fixed=1 original_heading=false scan=free "))
                continue;
            const auto field = line.find(count);
            require(field != std::string::npos, "fixed Takeoff did not report its work allowance");
            remaining.push_back(std::stoull(line.substr(field + count.size())));
        }
        require(remaining.size() >= 2 && remaining.back() < remaining.front(),
                "the next driver placement renewed the fixed route search allowance");
    }
    require(std::ranges::any_of(router.failure_decisions, [](const std::string &decision)
            { return decision.contains("TRUNK_LEASE_REJECT phase=replacement_proof") &&
                     decision.contains("resource=(3,4)/3"); }),
            "the fixture did not reject the first placement's replacement proof");
    if (original_owner)
    {
        const auto rejected_in_place = std::ranges::count_if(router.failure_decisions, [](const auto &decision)
        {
            return decision.contains("TRUNK_LEASE_REJECT phase=replacement_proof") &&
                decision.contains("resource=(1,4)/3") && decision.contains("occupied_landing=true");
        });
        // Count the refusals at the original driver slot across the whole move.
        // Called by count_if() to inspect the recorded replacement decisions.
        if (rejected_in_place != 1)
            std::cerr << profile.str();
        require(rejected_in_place == 1,
                "expected one refused proof at the original driver slot, got " + std::to_string(rejected_in_place));
        expectPath(mesh.route(*original_owner), original_route);
        expectPath(mesh.route(*sibling), moved_sibling);
    }
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(first_task), first_path);
    expectPath(mesh.route(second_task), replacement);
    require(router.pending_route_todo.empty(), "a rejected preemption queued an owner");
    mesh.audit();
}
// Check that sibling driver sites consume separate placement steps and refusal preserves every lease.
// Called by case818() with the next Takeoff available at the same or a different placement.
// Each fixed-placement trace reports its share of the remaining search allowance.

void case818()
{
    checkRejectedReplacement(false);
    checkRejectedReplacement(true);
    checkRejectedReplacement(false, true);
    checkRejectedReplacement(false, false, 1);
    checkRejectedReplacement(false, false, 2);
}
// Verify that a second site requires a second placement step after a refused Takeoff.
// Called by runRoutingEngineRegression() for 8.18_moving_trunks_retry_rejected_preemption.

} // namespace routing_engines
