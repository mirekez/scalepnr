#include "Mesh.h"
#include "RouteFork.h"
#include "RouteTreeAudit.h"

namespace routing_engines
{

static void checkSurvivingSibling(bool add_long_retained_route, bool needs_seven_tiles = false)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, sink{8, 4}, owner_source{4, 7};
    constexpr Coord fork{5, 6}, original_relay{7, 5}, sibling_relay{7, 7}, sibling_sink{8, 7};
    constexpr int request_dst = 41, original_dst = 42, sibling_dst = 43, bypass_dst = 44, joint = 63;
    auto requester = connection(mesh, source, sink);
    Route requested{mesh.pin(source, output_local, true),
                    mesh.jump(source, sink, output_local, request_dst, 0, true)};
    mesh.ground(requested, sink, request_dst, input_local, joint);

    auto &driver = mesh.cell(owner_source, "owner", {{"O", true}});
    auto &load = mesh.cell(sink, "displaced_input", {{"I1", false}});
    auto &other_load = mesh.cell(sibling_sink, "surviving_input", {{"I0", false}});
    auto &net = mesh.net(driver, "O", load, "I1", "branched_source");
    mesh.net(driver, "O", other_load, "I0", "branched_source");
    const auto victim = mesh.task(net, driver, load, "I1");
    auto sibling = mesh.task(net, driver, other_load);
    Route original{mesh.pin(owner_source, output_local, true),
                   mesh.jump(owner_source, fork, output_local, anchor_node, 0, true),
                   mesh.jump(fork, original_relay, anchor_node),
                   mesh.jump(original_relay, sink, anchor_node, original_dst)};
    mesh.ground(original, sink, original_dst, secondary_local, joint);

    Route surviving{original[0], original[1], mesh.jump(fork, sibling_relay, anchor_node, sibling_dst)};
    Route bypass{surviving[0], surviving[1], surviving[2]};
    if (needs_seven_tiles)
    {
        constexpr Coord turn{1, 7};
        bypass.push_back(mesh.jump(sibling_relay, turn, sibling_dst, anchor_node));
        bypass.push_back(mesh.jump(turn, sink, anchor_node, bypass_dst));
    }
    else
        bypass.push_back(mesh.jump(sibling_relay, sink, sibling_dst, bypass_dst));
    mesh.ground(bypass, sink, bypass_dst, secondary_local);
    surviving.push_back(mesh.jump(sibling_relay, sibling_sink, sibling_dst));
    mesh.ground(surviving, sibling_sink, anchor_node);

    if (add_long_retained_route)
    {
        const auto detour = mesh.line({original_relay, {6, 5}, {5, 5}, {4, 5}, {4, 4},
                                       {4, 3}, {5, 3}, {6, 3}, {7, 3}, sink},
                                      anchor_node, secondary_local);
        // The first hop of mesh.line() starts at a LOCAL. This detour starts
        // from the arrival that the displaced branch already owns.
        mesh.arc(original_relay, CB_NODE_DST, anchor_node, CB_NODE_SRC, detour[1].jump);
    }

    mesh.tile(sink).tile_type->pin_map.nodes[{"LUT6", "I0", 7}].setBit(background_input);
    mesh.finalize();
    mesh.store(victim, original);
    auto &router = mesh.router;
    require(router.routeFanoutTask(sibling), "could not establish the surviving sibling branch");
    expectPath(mesh.route(sibling), surviving);
    mesh.audit();

    router.moving_stage = router.moving_trunks_stage = true;
    router.route_preemption_enabled = true;
    std::string reason;
    const bool connected = router.routeWithDriverMoving(requester, nullptr, &reason,
        nullptr, nullptr, nullptr, nullptr, /*fixed_endpoints=*/true);
    require(connected, "could not prove the replacement from an intact sibling branch: " + reason);
    expectPath(mesh.route(requester), requested);
    expectPath(mesh.route(victim), bypass);
    expectPath(mesh.route(sibling), surviving);
    require(mesh.route(sibling).front().type == Wire::WIRE_TILE_PIN &&
                mesh.route(victim).front().type == Wire::WIRE_FORK &&
                mesh.route(victim).front().to == sibling_relay,
            "the surviving sibling must own the trunk up to the replacement fork");
    require(router.pending_route_todo.empty(), "replacement queued surviving routing work");
    mesh.audit();

    const auto sibling_binding = net.findRouteBinding(sibling.from, sibling.to, sibling.from_port,
                                                       sibling.to_port, sibling.net_name);
    require(fpga::unrouteNetRoute(net, sibling_binding.index), "could not remove the original sibling");
    expectPath(mesh.route(victim), bypass);
    mesh.audit();
}
// Verify that a sibling can supply a live prefix and later transfer its leases to the replacement.
// Called by case317() with a competing original prefix and with an outward sibling detour.

static size_t checkWiderSiblingOriginBounds(int additional_siblings = 0)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{6, 8}, sink{8, 8}, owner_source{6, 7}, fork{5, 8};
    constexpr Coord early{0, 8}, relay{1, 8}, late{8, 9}, sibling_sink{9, 9};
    constexpr Coord decoy_first{2, 9}, decoy_second{1, 9}, outside{0, 9}, return_tile{1, 7}, detour{1, 1};
    constexpr int request_dst = 41, original_dst = 42, replacement_dst = 44, shared_joint = 63;
    auto requester = connection(mesh, source, sink);
    Route requested{mesh.pin(source, output_local, true),
                    mesh.jump(source, sink, output_local, request_dst, 0, true)};
    mesh.ground(requested, sink, request_dst, input_local, shared_joint);
    auto &driver = mesh.cell(owner_source, "owner", {{"O", true}});
    auto &load = mesh.cell(sink, "displaced_input", {{"I1", false}});
    auto &other_load = mesh.cell(sibling_sink, "surviving_input", {{"I0", false}});
    auto &net = mesh.net(driver, "O", load, "I1", "branched_source");
    mesh.net(driver, "O", other_load, "I0", "branched_source");
    auto victim = mesh.task(net, driver, load, "I1");
    auto sibling = mesh.task(net, driver, other_load);

    Route original{mesh.pin(owner_source, output_local, true),
                   mesh.jump(owner_source, fork, output_local, anchor_node, 0, true),
                   mesh.jump(fork, sink, anchor_node, original_dst)};
    mesh.ground(original, sink, original_dst, secondary_local, shared_joint);
    Route surviving{original[0], original[1], mesh.jump(fork, early, anchor_node),
                    mesh.jump(early, relay, anchor_node), mesh.jump(relay, late, anchor_node),
                    mesh.jump(late, sibling_sink, anchor_node)};
    mesh.ground(surviving, sibling_sink, anchor_node);
    std::vector<Task> additional_tasks;
    std::vector<Route> additional_paths;
    for (int index = 0; index < additional_siblings; ++index)
    {
        const Coord terminal{9, 3 + index};
        auto &cell = mesh.cell(terminal, "additional_input_" + std::to_string(index), {{"I0", false}});
        mesh.net(driver, "O", cell, "I0", "branched_source");
        additional_tasks.push_back(mesh.task(net, driver, cell));
        Route &path = additional_paths.emplace_back(surviving.begin(), surviving.end() - 3);
        path.push_back(mesh.jump(late, terminal, anchor_node));
        mesh.ground(path, terminal, anchor_node);
    }
    Route bypass{surviving[0], surviving[1], surviving[2],
                 mesh.jump(early, detour, anchor_node),
                 mesh.jump(detour, sink, anchor_node, replacement_dst)};
    mesh.ground(bypass, sink, replacement_dst, secondary_local);

    constexpr int lanes = 10, first_lane_dst = 80;
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(late, decoy_first, anchor_node, first_lane_dst + lane, lane);
        for (int arrival = 0; arrival < lanes; ++arrival)
            mesh.jump(decoy_first, decoy_second, first_lane_dst + arrival, first_lane_dst + lane, lane);
        mesh.jump(decoy_second, outside, first_lane_dst + lane);
    }
    mesh.jump(outside, return_tile, anchor_node);
    mesh.jump(return_tile, sink, anchor_node, replacement_dst);

    mesh.finalize();
    mesh.store(victim, original);
    auto &router = mesh.router;
    require(router.routeFanoutTask(sibling), "could not establish the sibling for the wider proof");
    expectPath(mesh.route(sibling), surviving);
    for (size_t index = 0; index < additional_tasks.size(); ++index)
    {
        require(router.routeFanoutTask(additional_tasks[index]), "could not route an additional sibling");
        expectPath(mesh.route(additional_tasks[index]), additional_paths[index]);
    }
    router.route_preemption_enabled = true;
    const auto before = work(Engine::preemption_replacement);
    require(router.routeNetTask(requester), "could not replace the victim from the earlier sibling arrival");
    const auto expanded = work(Engine::preemption_replacement) - before;
    require(expanded < 200, "wider sibling replacement expanded " + std::to_string(expanded) + " states");
    expectPath(mesh.route(requester), requested);
    expectPath(mesh.route(victim), bypass);
    expectPath(mesh.route(sibling), surviving);
    for (size_t index = 0; index < additional_tasks.size(); ++index)
        expectPath(mesh.route(additional_tasks[index]), additional_paths[index]);
    mesh.audit();
    return expanded;
}
// Check that a wider proof ignores a decoy outside its own starting point's bounds.
// Called by case317().
// The decoy uses distinct JUMP lanes, each with a separate physical destination.

static void checkDownstreamFork(bool connected)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord source{1,4}, upstream{2,4}, departure{3,4}, contested{4,4}, first{5,4};
    constexpr Coord later{6,4}, load{7,4}, other{2,2}, sibling_end{3,2}, request_end{4,6};
    constexpr Coord child{6,6}, child_end{7,6}, other_end{6,2};
    auto request = connection(mesh, departure, request_end);
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(load, "sink", {{"I0", false}});
    auto &net = mesh.net(driver, "O", sink, "I0", "tree");
    auto owner = mesh.task(net, driver, sink);
    const auto branch = [&](Coord at, const char *name)
    {
        auto &cell = mesh.cell(at, name, {{"I0", false}});
        mesh.net(driver, "O", cell, "I0", "tree");
        return mesh.task(net, driver, cell);
    };
    // Create another sink of the displaced driver.
    // Called by checkDownstreamFork() for each dependent branch and the independent sibling.
    auto early = branch(child_end, "early");
    auto late = branch(other_end, "late");
    auto sibling = branch(sibling_end, "sibling");
    Route original{mesh.pin(source, output_local, true),
                   mesh.jump(source, upstream, output_local, anchor_node, 0, true),
                   mesh.jump(upstream, departure, anchor_node),
                   mesh.jump(departure, contested, anchor_node),
                   mesh.jump(contested, first, anchor_node),
                   mesh.jump(first, later, anchor_node),
                   mesh.jump(later, load, anchor_node)};
    mesh.ground(original, load, anchor_node);
    Route requested{mesh.pin(departure, output_local, true),
                    mesh.jump(departure, contested, output_local, anchor_node, 0, true),
                    mesh.jump(contested, request_end, anchor_node)};
    mesh.ground(requested, request_end, anchor_node);
    Route upstream_branch{mesh.jump(upstream, other, anchor_node), mesh.jump(other, sibling_end, anchor_node)};
    Route early_branch{mesh.jump(first, child, anchor_node), mesh.jump(child, child_end, anchor_node)};
    Route late_branch{mesh.jump(later, other_end, anchor_node)};
    mesh.ground(upstream_branch, sibling_end, anchor_node);
    mesh.ground(early_branch, child_end, anchor_node);
    mesh.ground(late_branch, other_end, anchor_node);
    // A shortcut to the owner pin would disconnect both children. The early child
    // itself has a return path that would create a cycle if used as an origin.
    mesh.jump(departure, load, anchor_node, 75);
    mesh.arc(load, CB_NODE_DST, 75, CB_NODE_LOCAL, input_local);
    mesh.jump(child, contested, anchor_node, 76);
    mesh.arc(contested, CB_NODE_DST, 76, CB_NODE_SRC, original[4].jump);
    Route bypass{original[0], original[1], upstream_branch.front()};
    if (connected)
    {
        bypass.push_back(mesh.jump(other, contested, anchor_node, 77));
        mesh.arc(contested, CB_NODE_DST, 77, CB_NODE_SRC, original[4].jump);
        bypass.push_back(original[4]);
        bypass.back().local = 77;
    }
    mesh.finalize();
    mesh.store(owner, original);
    const auto store_branch = [&](const Task &task, Route path, size_t parent)
    {
        path.front().pos = ROUTE_POS_FORK;
        path.front().owns_dst = false;
        require(pnr::commitPreparedRoute(path), "could not install the test branch");
        fillTilePinEndpoint(path.back(), *task.to, "I0", TILE_PIN_INPUT);
        path.insert(path.begin(), forkAfter(original[parent]));
        task.to->wires.push_back(std::move(path));
        auto index = attachNetRoute(net, *task.to, 0, &driver, task.to, "O", "I0", task.net_name);
        registerNetRouteTiles(net, task.to->wires.front(), index);
    };
    // Install one separately owned branch at its exact parent arrival.
    // Called by checkDownstreamFork() before preemption.
    store_branch(late, late_branch, 5);
    store_branch(early, early_branch, 4);
    store_branch(sibling, upstream_branch, 1);
    require(!malformedRouteTree(net, false), "a fork reference was counted as another lease");
    auto &stored = early.to->wires.front();
    Route saved = stored;
    stored = {original.front(), mesh.pin(source, input_local, false)};
    require(!malformedRouteTree(net, false), "a second load on the driver pin was rejected");
    stored = original;
    require(malformedRouteTree(net, false), "two independent claims on the same JUMP were accepted");
    net.route_protected = true;
    require(!malformedRouteTree(net, false), "a repeated clock path was counted twice");
    ++stored[1].jump;
    require(malformedRouteTree(net, false), "a clock arrival with two different parents was accepted");
    net.route_protected = false;
    stored = original;
    for (auto &step : stored)
    {
        step.shared = true;
        step.owns_dst = step.owns_anchor = false;
    }
    require(!malformedRouteTree(net, false), "a borrowed path was counted as an independent claim");
    stored[1].owns_anchor = true;
    require(malformedRouteTree(net, false), "a shared JUMP concealed a second lease on its DST");
    stored = std::move(saved);
    mesh.audit();
    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    const std::vector<RouteCutNode> cuts{{departure, CB_NODE_SRC, original[3].jump},
                                         {contested, CB_NODE_DST, anchor_node}};
    const bool proved = router.replacePreemptedRoutes(request, cuts, requested);
    require(proved == connected, connected ? "missed the sibling path to the first downstream fork"
                                          : "a disconnected child supplied its own source");
    if (connected)
        mesh.store(request, requested);
    Route expected = connected ? bypass : Route(original.begin(), original.begin() + 5);
    auto expected_child = expected;
    expected_child.insert(expected_child.end(), early_branch.begin(), early_branch.end());
    expectPath(mesh.route(early), expected_child);
    expected.push_back(original[5]);
    auto expected_late = expected;
    expected_late.insert(expected_late.end(), late_branch.begin(), late_branch.end());
    expectPath(mesh.route(late), expected_late);
    expected.insert(expected.end(), original.begin() + 6, original.end());
    expectPath(mesh.route(owner), expected);
    require(mesh.route(owner)[mesh.route(owner).size() - (original.size() - 5)].type == Wire::WIRE_CROSSBAR,
            "preemption rebuilt the intact tail");
    require(!malformedRouteTree(net, false), "replacement made duplicate claims on the tree");
    require(router.pending_route_todo.empty(), "preemption deferred an affected branch");
    mesh.audit();
}
// Check that preemption reconnects the first downstream fork without using a detached child.
// Called by case317() with and without the sibling detour.
// Each borrowed fragment carries its own lease flags, including the terminal pin.

void case317()
{
    checkDownstreamFork(false);
    checkDownstreamFork(true);
    checkSurvivingSibling(false);
    checkSurvivingSibling(true);
    checkSurvivingSibling(false, true);
    const size_t one_sibling = checkWiderSiblingOriginBounds();
    const size_t six_siblings = checkWiderSiblingOriginBounds(5);
    require(six_siblings <= one_sibling + 10,
            "six siblings spent " + std::to_string(six_siblings) + " states after one spent " +
                std::to_string(one_sibling));
}
// Check downstream fork preservation, sibling replacements and work on an unreachable origin.
// Called by runRoutingEngineRegression() for 3.17_replacement_uses_surviving_sibling.

} // namespace routing_engines
