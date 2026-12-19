#include "Mesh.h"
#include "RouteMoving.h"
#include "RouteTaskObserver.h"
#include "on_return.h"

#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <sstream>

namespace routing_engines
{
namespace
{

// Check whether Moving keeps a colocated mux with the register it drives.
// Used by case83() for both the fabric-input and mandatory packing topologies.
static void checkRegisterCluster(bool mandatory)
{
    using namespace fpga;
    Mesh mesh;
    const Coord site{4, 4};
    auto &tile = mesh.tile(site);
    auto &elements = tile.tile_type->elements;
    elements.push_back({.name = "mux", .type = ELEMENT_MUXF8});
    elements.push_back({.name = "register", .type = ELEMENT_FD});
    if (mandatory)
    {
        elements[elements.size() - 2].right_blockers[0] = 1;
        elements.back().left_blockers[0] = 1;
    }

    auto &driver = mesh.cell(site, "driver", {{"O", true}}, false, "MUXF8", 2);
    auto &sink = mesh.cell(site, "sink", {{"D", false}}, false, "FDRE", 0);
    mesh.net(driver, "O", sink, "D", "data");
    tile.invalidatePlacementCaches();
    const auto sink_cluster = pnr::route_detail::strictMoveCluster(&sink);
    const auto driver_cluster = pnr::route_detail::strictMoveCluster(&driver);
    require(std::ranges::count(sink_cluster, &driver) == int(mandatory) &&
                std::ranges::count(driver_cluster, &sink) == int(mandatory),
            "Moving grouped a mux and register differently from their packing dependency");
}

// Move a blocked sink to a packable Landing and check the invalidated transit victim.
// Called by case83() with newly admitted and previously completed sinks.
void checkSinkRelocation(bool free_old_ingress, bool previously_completed = false)
{
    using namespace fpga;
    Mesh mesh;
    const Coord old_driver{1, 4}, new_driver{2, 4}, relay{4, 4};
    const Coord old_sink{7, 4}, bad_sink{8, 4}, disconnected_sink{8, 5};
    const Coord new_sink{7, 5}, farther_sink{9, 4};
    auto &driver = mesh.cell(new_driver, "driver", {{"O", true}}, true);
    auto &sink = mesh.cell(old_sink, "sink", {{"I0", false}, {"I1", false}}, true);
    sink.outline.fixed = sink.pnr_completed = previously_completed;
    driver.outline.fixed = true;
    mesh.packable(bad_sink);
    mesh.packable(disconnected_sink);
    mesh.packable(new_sink);
    mesh.packable(farther_sink);
    auto &net = mesh.net(driver, "O", sink, "I0", "trunk");
    auto task = mesh.task(net, driver, sink);

    constexpr int root = 100;
    auto &constant = mesh.cell(old_sink, "constant", {{"O", true}});
    auto &const_net = mesh.net(constant, "O", sink, "I1", "VCC_NET");
    auto const_input = mesh.task(const_net, constant, sink, "I1");
    const_net.distributed_source = const_net.distributed_one = const_net.route_protected = true;
    Referable<rtl::Port> literal_port;
    literal_port.name = "one";
    literal_port.type = rtl::Port::PORT_OUT;
    literal_port.is_global = true;
    literal_port.designator = -2;
    Referable<rtl::Conn> literal;
    literal.port_ref.set(&literal_port);
    literal.inst_ref.set(&mesh.tech.design.top);
    sink.conns[1].port_ref->designator = -2;
    sink.conns[1].set(&literal);
    mesh.tech.design.VCC = &literal;
    for (const auto coord : {old_sink, bad_sink, disconnected_sink, new_sink, farther_sink})
    {
        auto &tile = mesh.tile(coord);
        tile.cb_type->constant_one_nodes.setBit(root);
        tile.tile_type->pin_map.input_nodes[tile.getNodeNum("LUT6", "I0", 3)] =
            NodeMask{0, 1} << input_local;
        tile.tile_type->pin_map.input_nodes[tile.getNodeNum("LUT6", "I1", 3)] =
            NodeMask{0, 1} << secondary_local;
    }

    for (const auto coord : {old_sink, disconnected_sink, new_sink, farther_sink})
        mesh.arc(coord, CB_NODE_LOCAL, root, CB_NODE_LOCAL, secondary_local);

    mesh.arc(old_sink, CB_NODE_DST, background_dst, CB_NODE_LOCAL, input_local);
    if (free_old_ingress)
    {
        mesh.jump({7, 3}, old_sink, 64, 63);
        mesh.arc(old_sink, CB_NODE_DST, 63, CB_NODE_LOCAL, input_local);
    }
    mesh.line({new_driver, relay, bad_sink});
    mesh.jump({8, 6}, disconnected_sink, 33);
    mesh.arc(disconnected_sink, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, input_local);
    const auto proposed = mesh.line({new_driver, new_sink});
    const auto victim = occupyJump(mesh, proposed[1]);
    mesh.line({old_driver, {5, 4}, farther_sink});
    mesh.finalize();
    // Leave one data input slot beside the protected background in each trial Tile.
    for (const auto coord : {old_sink, bad_sink, disconnected_sink, new_sink, farther_sink})
        mesh.tile(coord).packing_input_limit = 2;
    require(mesh.router.routeDistributedLocalTask(const_input),
            "could not route the old sink's Const input");
    mesh.router.route_preemption_enabled = true;
    std::string reason;
    const auto before = work(Engine::moving_destination);
    const bool complete = mesh.router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(complete, reason);
    require(sink.coord == new_sink && driver.coord == new_driver,
            "the trunk did not continue past the disconnected Landing");
    require(!sink.pnr_completed, "the committed sink move left its old admission complete");
    require(work(Engine::moving_destination) > before,
            "no forward trace ran from the fixed driver");
    expectPath(mesh.route(task), proposed);
    expectPath(mesh.route(victim.task), victim.bypass);
    expectPath(mesh.route(task), proposed);
    require(mesh.router.routeTaskIsComplete(const_input) &&
                mesh.route(const_input).back().from == new_sink &&
                !mesh.tile(old_sink).isPinNodeLeased(secondary_local),
            "the moved sink's Const input was not reconnected in the same call");
    require(mesh.router.route_stats.preempt_success == 1 &&
                mesh.router.pending_route_todo.empty(),
            "Landing made an unexpected cut or left pending work");
    mesh.audit();
}

void checkSinkRetryAfterInputFailure(bool feedback, bool previously_completed = false,
                                    bool move_receiver = false)
{
    Mesh mesh;
    const Coord source{3, 4}, control{3, 6}, old{7, 4}, first{8, 4}, selected{8, 5};
    const Coord receiver_site{9, 7}, receiver_new{9, 8};
    auto &driver = mesh.cell(source, "driver", {{"O", true}, {"I0", false}});
    auto &other = mesh.cell(control, "other_driver", {{"O", true}});
    auto &sink = mesh.cell(old, "sink", {{"I0", false}, {"I1", false}, {"O", true}}, true);
    sink.outline.fixed = sink.pnr_completed = previously_completed;
    auto &consumer = feedback ? driver : mesh.cell(receiver_site, "receiver", {{"I0", false}}, move_receiver);
    consumer.outline.fixed = !move_receiver;
    driver.outline.fixed = true;
    mesh.packable(first);
    mesh.packable(selected);
    auto &trunk = mesh.net(driver, "O", sink, "I0", "trunk");
    auto task = mesh.task(trunk, driver, sink);
    auto &input = mesh.net(other, "O", sink, "I1", "other_input");
    auto input_task = mesh.task(input, other, sink, "I1");
    mesh.line({source, {5, 4}, first});
    // Map I1 at the first position through a LOCAL with no driver or ingress.
    mesh.arc(first, CB_NODE_LOCAL, 45, CB_NODE_LOCAL, secondary_local);
    const auto proposed = mesh.line({source, {5, 5}, selected});
    Route secondary{mesh.pin(control, output_local, true),
                    mesh.jump(control, {5, 6}, output_local, 59, 0, true),
                    mesh.jump({5, 6}, selected, 59, 60)};
    mesh.ground(secondary, selected, 60, secondary_local);
    auto &output = mesh.net(sink, "O", consumer, "I0", "displaced_output");
    auto output_task = mesh.task(output, sink, consumer);
    auto original_output = mesh.line({old, {7, 7}, consumer.coord});
    auto selected_output = mesh.line({selected, {8, 7}, move_receiver ? receiver_new : consumer.coord});
    if (move_receiver)
        mesh.packable(receiver_new);
    mesh.finalize();
    mesh.store(output_task, original_output);

    std::string reason;
    std::ostringstream profile;
    const bool check_independent = !feedback && !previously_completed && !move_receiver;
    const auto run = [&]
    {
        if (!check_independent)
            return mesh.router.moveUnfinishedTrunk(task, nullptr, &reason);

        const char *previous = std::getenv("SCALEPNR_PROFILE_TASK_NET");
        const auto filter = previous ? std::optional<std::string>{previous} : std::nullopt;
        auto *stream = std::cerr.rdbuf(profile.rdbuf());
        const on_return restore([&]
        {
            std::cerr.rdbuf(stream);
            if (filter)
                setenv("SCALEPNR_PROFILE_TASK_NET", filter->c_str(), 1);
            else
                unsetenv("SCALEPNR_PROFILE_TASK_NET");
        });
        setenv("SCALEPNR_PROFILE_TASK_NET", task.net_name.c_str(), 1);
        return mesh.router.moveUnfinishedTrunk(task, nullptr, &reason);
    };
    // Capture candidate Landing decisions for the blocked input case.
    // Called by checkSinkRetryAfterInputFailure() before auditing the selected paths.
    const bool complete = run();
    require(complete, reason);
    if (check_independent)
        require(profile.str().contains("fixed=true aim=(8,5)") &&
                    !profile.str().contains("fixed=true aim=(8,4)"),
                "the disconnected input must reject the slot before its fixed retrace");
    require(sink.coord == selected, "the sink kept a placement with an unroutable second input");
    if (move_receiver)
        require(consumer.coord == receiver_new, "the displaced output did not move its downstream sink");
    expectPath(mesh.route(task), proposed);
    expectPath(mesh.route(input_task), secondary);
    expectPath(mesh.route(output_task), selected_output);
    require(mesh.router.pending_route_todo.empty(), "sink retry left unresolved work");
    mesh.audit();
}
// Retry the sink and restore its output at the placed or newly moved consumer.
// Called by case83() with newly admitted and previously completed sinks.

void checkPublishedSinkOutputRejection(int depth_limit)
{
    Mesh mesh;
    const Coord source{3, 4}, original{7, 4}, rejected{8, 4}, selected{8, 5};
    const Coord island{9, 3}, load_site{9, 7};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(original, "moving_sink", {{"I0", false}, {"O", true}}, true);
    auto &load = mesh.cell(load_site, "fixed_load", {{"I0", false}});
    driver.outline.fixed = load.outline.fixed = true;
    mesh.packable(rejected);
    mesh.packable(selected);

    auto &trigger = mesh.net(driver, "O", sink, "I0", "trigger");
    auto &displaced = mesh.net(sink, "O", load, "I0", "displaced");
    auto task = mesh.task(trigger, driver, sink);
    const auto output = mesh.task(displaced, sink, load);
    mesh.line({source, {5, 4}, rejected});
    const auto isolated = mesh.jump(rejected, island, output_local, anchor_node, 0, true);
    const auto expected_trigger = mesh.line({source, {5, 5}, selected});
    const auto expected_output = mesh.line({selected, {8, 7}, load_site});
    mesh.store(output, mesh.line({original, {7, 7}, load_site}));
    mesh.finalize();

    auto &router = mesh.router;
    using pnr::route_detail::RouteTaskObserver;
    bool attempted_isolated_output = false;
    const auto observe = [&](const Task &active, std::string_view, bool entering)
    {
        if (entering && active.net == &displaced && sink.coord == rejected)
            attempted_isolated_output |= router.routeTaskIsComplete(task);
    };
    // Observe the displaced output while the rejected sink still has a complete trunk.
    // Called by the routing task observer before the output tries to reconnect.
    const RouteTaskObserver::Callback observer = observe;
    const auto *previous = std::exchange(RouteTaskObserver::current, &observer);
    const on_return restore_observer([&] { RouteTaskObserver::current = previous; });
    std::string reason;
    auto &limit = pnr::route_detail::moving_depth_limit;
    const auto saved_limit = limit;
    const on_return restore_limit([&] { limit = saved_limit; });
    limit = depth_limit;
    const bool complete = router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(attempted_isolated_output, "the first sink was rejected before its trunk and output were tried");
    if (depth_limit == 1)
    {
        require(!complete && sink.coord == original && router.routeTaskIsComplete(output) &&
                    !router.routeTaskIsComplete(task) && router.pending_route_todo.empty(),
                "a rejected sink placement retained work or tried a second site");
        mesh.audit();
        return;
    }
    require(complete, reason);
    require(sink.coord == selected && driver.coord == source && load.coord == load_site,
            "the failed sink output did not lead to the next Landing");
    const auto resumed = std::ranges::count_if(router.failure_decisions, [&](const auto &decision)
    {
        return decision.contains("MOVING_SINK_RESUME net=\"" + task.net_name + "\"");
    });
    // Count the handoff from the published rejected sink to the selected Landing.
    // Called by count_if() after the normal Trunk routing entry has completed.
    require(resumed == 1, "the trunk did not continue from the next published sink exactly once");
    expectPath(mesh.route(task), expected_trigger);
    expectPath(mesh.route(output), expected_output);
    require(!mesh.tile(rejected).isPinNodeLeased(input_local) &&
            !mesh.tile(rejected).cb.src_busy.nodes.testBit(isolated.jump),
            "the rejected sink kept its private Landing or output Takeoff");
    require(router.pending_route_todo.empty(), "the trunk continuation queued the displaced output");
    mesh.audit();
}
// Finish a trunk at a new Landing after a published sink isolates its output.
// Called by case83() to check that the handoff occurs after incident routing rejects the first sink.

static void checkLiveDriverAfterSinkRetry(bool connected_driver)
{
    Mesh mesh;
    constexpr Coord old_driver{2, 4}, working_driver{5, 4}, decoy_driver{3, 5};
    constexpr Coord old_sink{7, 4}, first_sink{8, 4}, second_sink{8, 5};
    constexpr Coord relay{6, 6}, disconnected_output{7, 2}, load_site{9, 7};
    auto &driver = mesh.cell(connected_driver ? working_driver : old_driver, "driver", {{"O", true}}, true);
    auto &sink = mesh.cell(old_sink, "sink", {{"I0", false}, {"O", true}}, true);
    auto &load = mesh.cell(load_site, "load", {{"I0", false}}, true);
    sink.outline.fixed = sink.pnr_completed = true;
    load.outline.fixed = true;
    for (const auto site : {working_driver, decoy_driver, first_sink, second_sink})
        mesh.packable(site);

    auto &net = mesh.net(driver, "O", sink, "I0", "trunk");
    auto &output_net = mesh.net(sink, "O", load, "I0", "output");
    auto trunk = mesh.task(net, driver, sink);
    const auto output = mesh.task(output_net, sink, load);
    mesh.line({working_driver, first_sink});
    const auto expected = mesh.line({working_driver, relay, second_sink}, output_local, input_local, 1);
    mesh.line({decoy_driver, second_sink});
    mesh.line({first_sink, disconnected_output});
    mesh.line({second_sink, load_site});
    mesh.store(output, mesh.line({old_sink, load_site}));
    mesh.finalize();

    auto &router = mesh.router;
    std::string reason;
    const bool complete = router.moveUnfinishedTrunk(trunk, nullptr, &reason);
    if (!connected_driver)
    {
        require(!complete && driver.coord == old_driver && sink.coord == old_sink &&
                    router.routeTaskIsComplete(output) && router.pending_route_todo.empty(),
                "an unreachable placement must leave the old endpoints and output intact");
        mesh.audit();
        return;
    }
    require(complete && router.routeTaskIsComplete(output), reason);
    const bool retried_sink = std::ranges::any_of(router.failure_decisions, [&](const auto &decision)
    {
        return decision.contains("MOVING_SINK_RESUME net=\"" + trunk.net_name + "\"");
    });
    // Verify that the first Landing was published and then rejected.
    // Called by the decision scan after Moving Trunks has completed both routes.
    require(retried_sink, "the forward trace did not resume after the first sink failed");
    require(sink.coord == second_sink && driver.coord == working_driver,
            "a sink retry changed the fixed endpoint of the trace");
    expectPath(mesh.route(trunk), expected);
    mesh.audit();
}
// Keep the driver available for an early placed Takeoff when Moving Trunks tries another sink site.
// Called by case83() after the published sink output rejection case.
// Each legal candidate Tile has a different resolved Takeoff and input Landing.

// Reopen Landing in a later trunk request after moving a previously admitted driver.
// Used by case83() to exercise placement eligibility after the first request returns.
void checkPreviouslyAdmittedCellCanMoveAgain()
{
    Mesh mesh;
    const Coord old{1, 4}, first{4, 4}, second{4, 5}, load{8, 4}, control{0, 1};
    auto &cell = mesh.cell(old, "admitted_cell", {{"I0", false}, {"O", true}}, true);
    auto &driver = mesh.cell(control, "input_driver", {{"O", true}});
    auto &receiver = mesh.cell(load, "output_sink", {{"I0", false}});
    cell.outline.fixed = cell.pnr_completed = true;
    driver.outline.fixed = receiver.outline.fixed = true;
    mesh.packable(first);
    mesh.packable(second);

    auto &output = mesh.net(cell, "O", receiver, "I0", "output");
    auto out_task = mesh.task(output, cell, receiver);
    auto &input = mesh.net(driver, "O", cell, "I0", "input");
    auto in_task = mesh.task(input, driver, cell);
    const auto first_out = mesh.line({first, {6, 4}, load});
    const auto first_in = mesh.line({control, {2, 2}, first});
    const auto second_out = mesh.line({second, {6, 5}, load}, output_local, input_local, 2);
    const auto second_in = mesh.line({control, {2, 3}, second}, output_local, input_local, 2);
    mesh.finalize();

    auto &router = mesh.router;
    router.route_preemption_enabled = false;
    std::string reason;
    require(router.moveUnfinishedTrunk(out_task, nullptr, &reason), reason);
    require(cell.coord == first && !cell.pnr_completed,
            "the first trunk did not reopen the previously admitted placement");
    expectPath(mesh.route(out_task), first_out);
    expectPath(mesh.route(in_task), first_in);

    const auto binding = input.findRouteBinding(&driver, &cell, "O", "I0", in_task.net_name);
    require(fpga::discardNetBranch(input, binding.index), "could not release the reopened input");
    const auto transit = occupyJump(mesh, first_in[2]);
    mesh.finalize();

    const bool complete = router.moveUnfinishedTrunk(in_task, nullptr, &reason);
    require(complete && cell.coord == second,
            "the reopened cell was unavailable to a later Landing request: " + reason);
    require(cell.outline.fixed && cell.pnr_reopened && !cell.pnr_completed,
            "reopening routing lost the admitted placement freeze");
    expectPath(mesh.route(in_task), second_in);
    expectPath(mesh.route(out_task), second_out);
    expectPath(mesh.route(transit.task), transit.original);
    mesh.audit();
}

void checkOccupiedLandingWithFreeIngress(bool typed_driver_approach,
                                           bool resolved_decoy = false)
{
    using namespace fpga;
    Mesh mesh;
    const Coord driver{3, 4}, relay{5, 4}, sink{8, 4}, dangling{8, 3};
    auto task = connection(mesh, driver, sink);
    task.to->outline.fixed = true;
    const auto proposed = mesh.line({driver, relay, sink});
    const auto victim = occupyJump(mesh, proposed[2], true);
    if (typed_driver_approach)
    {
        task.from->outline.fixed = true;
        mesh.tile(relay).cb_type->dst_src[anchor_node].nodes.clearBit(proposed[2].jump);
        mesh.arc(relay, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, 306);
        mesh.arc(relay, CB_NODE_LOCAL, 306, CB_NODE_LOCAL, 307);
        mesh.arc(relay, CB_NODE_LOCAL, 307, CB_NODE_SRC, proposed[2].jump);

        // A dense typed component can be on the sink or behind a resolved LOCAL link.
        const Coord decoy = resolved_decoy ? Coord{9, 6} : sink;
        constexpr int resolved_source_local = 190;
        const int decoy_terminal = resolved_decoy ? resolved_source_local : input_local;
        for (int joint = 60; joint < 69; ++joint)
        {
            mesh.arc(decoy, CB_NODE_JOINT, joint, CB_NODE_LOCAL, decoy_terminal);
            for (int previous = 60; previous < 69; ++previous)
                if (joint != previous)
                    mesh.arc(decoy, CB_NODE_JOINT, previous, CB_NODE_JOINT, joint);
        }
        if (resolved_decoy)
        {
            CBType::ResolvedLocal link{};
            link.delta = sink - decoy;
            link.target_cb_type_id = mesh.tile(sink).cb_type->type_id;
            link.target_nodes.setBit(input_local);
            mesh.tile(decoy).cb_type->local_by_local[resolved_source_local].push_back(link);
        }
    }

    constexpr int free_entry = 33, disconnected_arrival = 34;
    mesh.jump(dangling, sink, disconnected_arrival, free_entry, 15);
    mesh.arc(sink, CB_NODE_DST, free_entry, CB_NODE_LOCAL, input_local);
    mesh.finalize();
    require(!mesh.tile(sink).cb.dst_busy.nodes.testBit(free_entry),
            "the disconnected Landing entry must be free");

    mesh.router.route_preemption_enabled = true;
    std::string reason;
    const bool complete = mesh.router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(complete, reason);
    require(task.from->coord == driver && task.to->coord == sink,
            "the proven occupied Landing should keep both placements");
    expectPath(mesh.route(task), proposed);
    expectPath(mesh.route(victim.task), victim.bypass);
    expectPath(mesh.route(task), proposed);
    require(mesh.router.routeTaskIsComplete(victim.task) &&
                mesh.router.route_stats.preempt_success == 1 &&
                mesh.router.pending_route_todo.empty(),
            "the stage did not restore the occupied entry's transit owner");
    mesh.audit();
}
// Use an occupied Landing after another available ingress fails to reach the driver.
// Called by case83() with compact, typed, and resolved LOCAL approaches.

} // namespace

void case83()
{
    checkRegisterCluster(false);
    checkRegisterCluster(true);
    checkSinkRelocation(false);
    checkSinkRelocation(true);
    checkSinkRelocation(false, true);
    checkSinkRetryAfterInputFailure(false);
    checkSinkRetryAfterInputFailure(true);
    checkSinkRetryAfterInputFailure(false, true);
    checkSinkRetryAfterInputFailure(false, false, true);
    checkPublishedSinkOutputRejection(1);
    checkPublishedSinkOutputRejection(2);
    checkLiveDriverAfterSinkRetry(false);
    checkLiveDriverAfterSinkRetry(true);
    checkPreviouslyAdmittedCellCanMoveAgain();
    checkOccupiedLandingWithFreeIngress(false);
    checkOccupiedLandingWithFreeIngress(true);
    checkOccupiedLandingWithFreeIngress(true, true);
}
// Exercise Landing preemption at relocated and fixed sink placements.
// Called by runRoutingEngineRegression() for 8.3_moving_trunks_move_landing_preemption.

} // namespace routing_engines
