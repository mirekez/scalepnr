#include "ElapsedClock.h"
#include "Mesh.h"
#include "FinishDriverPlacement.h"
#include "MovingLimits.h"
#include "MovingRollback.h"
#include "RouteMoving.h"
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

// Route a local constant and recursively move the driver of an ordinary input.
// Used by case82() to exercise recursive input routing.
void checkRecursiveInputs()
{
    Mesh m;
    const Coord old{0, 5}, selected{3, 5}, parent{9, 5};
    auto &driver = m.cell(old, "ordinary_driver", {{"I0", false}, {"O", true}}, true);
    auto &control = m.cell({1, 2}, "upstream_driver", {{"O", true}});
    auto &load = m.cell(parent, "parent", {{"I0", false}, {"I1", false}}, true);
    auto &constant = m.cell({9, 6}, "constant_root", {{"O", true}});
    m.packable(selected);
    auto &signal = m.net(driver, "O", load, "I0", "ordinary");
    auto &upstream = m.net(control, "O", driver, "I0", "upstream");
    auto &local = m.net(constant, "O", load, "I1", "local_constant");
    local.route_protected = true;
    local.distributed_source = true;
    local.distributed_one = false;
    const auto proposed = m.line({selected, {6, 5}, parent});
    const auto before_driver = m.line({{1, 2}, {2, 3}, selected});
    const int root = 310;
    m.tile(parent).cb_type->constant_zero_nodes.setBit(root);
    m.arc(parent, fpga::CB_NODE_LOCAL, root, fpga::CB_NODE_LOCAL, secondary_local);
    m.finalize();
    m.router.moving_stage = true;
    auto ordinary = m.task(signal, driver, load);
    auto constant_task = m.task(local, constant, load, "I1");
    std::vector<Task> inputs{ordinary, constant_task};
    std::string reason;
    const bool completed = runIsolatedMovingTrace(m.router, ordinary.net_name, [&]
    {
        return m.router.moveInputSources(inputs, &reason);
    });
    require(completed, reason);
    require(driver.coord == selected && inputs.size() == 1,
            "recursive inputs did not finish the constant and move the ordinary driver");
    expectPath(m.route(ordinary), proposed);
    expectPath(m.route(m.task(upstream, control, driver)), before_driver);
    const auto &local_route = m.route(constant_task);
    require(local_route.size() == 2 && local_route.front().from_node == root &&
                local_route.back().local == secondary_local && m.router.pending_route_todo.empty(),
            "distributed input did not finish locally in the same stack");
    m.audit();
}

// Capture the driver's probe counts or the endpoints of one input's placed search.
// Called by checkPackedInputReservations() and checkCachedDriverAfterRollback().
template<class Move>
bool profileDriverMove(const Task &task, std::ostringstream &profile, Move &&move)
{
    const char *previous = std::getenv("SCALEPNR_PROFILE_TASK_NET");
    const auto filter = previous ? std::optional<std::string>{previous} : std::nullopt;
    auto *stream = std::cout.rdbuf(profile.rdbuf());
    const on_return restore([&]
    {
        std::cout.rdbuf(stream);
        if (filter)
            setenv("SCALEPNR_PROFILE_TASK_NET", filter->c_str(), 1);
        else
            unsetenv("SCALEPNR_PROFILE_TASK_NET");
    });
    setenv("SCALEPNR_PROFILE_TASK_NET", task.net_name.c_str(), 1);
    return move();
}

// Reject a driver position where packing reserves a different input's only free Landing JOINT.
// Used by case82() to check the live reservations before Moving publishes a driver placement.
// Verify the packed input reservations at a new driver position.
// Called by case82() with two independently routed inputs.
void checkPackedInputReservations()
{
    using namespace fpga;
    Mesh mesh;
    const Coord old{0, 4}, blocked{6, 4}, selected{5, 6}, sink{8, 4}, control{4, 4};
    constexpr int local_output = 40, first_arrival = 61, second_arrival = 62, shared_joint = 50;
    auto &driver = mesh.cell(old, "driver", {{"I0", false}, {"I1", false}, {"O", true}}, true);
    auto &near_input = mesh.cell(blocked, "near_input", {{"O", true}}, false, "LUT6", 11);
    auto &far_input = mesh.cell(control, "far_input", {{"O", true}});
    auto &load = mesh.cell(sink, "load", {{"I0", false}});
    near_input.outline.fixed = far_input.outline.fixed = load.outline.fixed = true;
    mesh.packable(blocked);
    mesh.packable(selected);
    auto &blocked_tile = mesh.tile(blocked);
    blocked_tile.tile_type->pin_map.output_nodes[blocked_tile.getNodeNum("LUT6", "O", 11)]
        .setBit(local_output);
    blocked_tile.cb_type->local_output_nodes.setBit(local_output);

    auto &out = mesh.net(driver, "O", load, "I0", "output");
    auto &near_net = mesh.net(near_input, "O", driver, "I0", "near_input");
    auto &far_net = mesh.net(far_input, "O", driver, "I1", "far_input");
    auto output = mesh.task(out, driver, load);
    mesh.line({blocked, sink});
    const auto selected_output = mesh.line({selected, sink});

    // I0 can use a local path before packing. Its fabric entry reserves the
    // same JOINT that I1 needs because I1's other arrival belongs to the background.
    mesh.arc(blocked, CB_NODE_LOCAL, local_output, CB_NODE_LOCAL, input_local);
    mesh.jump(control, blocked, output_local, second_arrival, 1, true);
    mesh.arc(blocked, CB_NODE_DST, second_arrival, CB_NODE_JOINT, shared_joint);
    mesh.arc(blocked, CB_NODE_JOINT, shared_joint, CB_NODE_LOCAL, input_local);
    mesh.arc(blocked, CB_NODE_JOINT, shared_joint, CB_NODE_LOCAL, secondary_local);
    mesh.arc(blocked, CB_NODE_DST, background_dst, CB_NODE_LOCAL, secondary_local);

    Route selected_near{mesh.pin(blocked, local_output, true),
                        mesh.jump(blocked, selected, local_output, first_arrival, 1, true)};
    mesh.ground(selected_near, selected, first_arrival, input_local);
    Route selected_far{mesh.pin(control, output_local, true),
                       mesh.jump(control, selected, output_local, second_arrival, 1, true)};
    mesh.ground(selected_far, selected, second_arrival, secondary_local);
    mesh.finalize();

    auto far_task = mesh.task(far_net, far_input, driver, "I1");
    std::string reason;
    std::ostringstream profile;
    // Record the far input's placed search endpoints during the driver move.
    // Called by profileDriverMove() before checking completed routes.
    require(profileDriverMove(far_task, profile, [&]
    {
        return mesh.router.moveUnfinishedTrunk(output, nullptr, &reason);
    }), reason);
    require(!profile.str().contains(" sink=(6,4)/3"),
            "Moving tried routing the input at the blocked driver position");
    require(driver.coord == selected, "Moving published a driver whose packed inputs could not Ground");
    expectPath(mesh.route(output), selected_output);
    expectPath(mesh.route(mesh.task(near_net, near_input, driver)), selected_near);
    expectPath(mesh.route(far_task), selected_far);
    mesh.audit();
}

// Route feedback while its driver placement and input work belong to a parent move.
// Used by case82() with a path at the current placement and at an alternative Tile.
void checkActiveFeedbackDriver(bool at_current_placement)
{
    Mesh mesh;
    const Coord source{2, 4}, alternative{3, 4}, relay{5, 4}, sink{8, 4};
    auto &driver = mesh.cell(source, "feedback_driver", {{"I0", false}, {"O", true}}, true);
    auto &peer = mesh.cell(sink, "feedback_peer", {{"I0", false}, {"O", true}}, true);
    mesh.packable(alternative);
    auto &feedback = mesh.net(driver, "O", peer, "I0", "feedback");
    auto task = mesh.task(feedback, driver, peer);
    auto &unresolved = mesh.net(peer, "O", driver, "I0", "parent_input");
    const auto parent_input = mesh.task(unresolved, peer, driver);
    const auto proposed = mesh.line({at_current_placement ? source : alternative, relay, sink});
    mesh.finalize();

    mesh.router.moving_input_cells.insert(&driver);
    std::string reason;
    const bool complete = mesh.router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(complete == at_current_placement,
            "unexpected result for an active feedback driver: " + reason);
    if (complete)
        expectPath(mesh.route(task), proposed);
    require(driver.coord == source && peer.coord == sink &&
                mesh.router.moving_input_cells.contains(&driver),
            "the feedback connection changed the parent move's placement or recursion guard");
    require(!mesh.router.routeTaskIsComplete(parent_input) &&
                mesh.router.pending_route_todo.empty(),
            "the feedback connection took over the parent move's unresolved input");
    mesh.audit();
}

// Reconnect a moved driver's former trunk as a Fanout rooted at its new Takeoff.
// Used by case82() to check that Moving Trunks completes a displaced output.
void checkDisplacedDriverOutput()
{
    Mesh mesh;
    const Coord old{1, 3}, selected{3, 5}, fork{5, 5}, sink{8, 5}, sibling{5, 2};
    auto &driver = mesh.cell(old, "driver", {{"O", true}}, true);
    auto &load = mesh.cell(sink, "trunk_sink", {{"I0", false}});
    auto &consumer = mesh.cell(sibling, "former_sink", {{"I0", false}});
    load.outline.fixed = true;
    mesh.packable(selected);
    auto &net = mesh.net(driver, "O", load, "I0", "signal");
    mesh.net(driver, "O", consumer, "I0", "signal");
    auto trigger = mesh.task(net, driver, load);
    const auto displaced = mesh.task(net, driver, consumer);
    mesh.store(displaced, mesh.line({old, {3, 3}, sibling}));
    const auto trunk = mesh.line({selected, fork, sink});
    Route branch{trunk[0], trunk[1], mesh.jump(fork, sibling, anchor_node)};
    mesh.ground(branch, sibling, anchor_node);
    mesh.finalize();

    std::string reason;
    const bool moved = mesh.router.moveUnfinishedTrunk(trigger, nullptr, &reason);
    require(moved, reason);
    expectPath(mesh.route(trigger), trunk);
    require(driver.coord == selected && mesh.router.fanout_route_todo.empty() &&
                mesh.router.pending_route_todo.empty() && mesh.router.routeTaskIsComplete(displaced),
            "Moving did not reconnect the former driver output before returning");
    expectPath(mesh.route(displaced), branch);
    mesh.audit();
}

// Keep a driver's placement while a parent request owns a complete route from it.
// Used by case82() to exercise a recursive sibling trunk under a published request.
void checkPublishedSourceRemainsPlaced(bool at_current_placement)
{
    Mesh mesh;
    const Coord old{1, 3}, selected{3, 5}, parent{5, 2}, child{8, 5};
    auto &driver = mesh.cell(old, "driver", {{"O", true}}, true);
    auto &parent_sink = mesh.cell(parent, "parent_sink", {{"I0", false}});
    auto &child_sink = mesh.cell(child, "child_sink", {{"I0", false}});
    child_sink.outline.fixed = true;
    mesh.packable(selected);
    auto &net = mesh.net(driver, "O", parent_sink, "I0", "shared_driver");
    mesh.net(driver, "O", child_sink, "I0", "shared_driver");
    const auto enclosing = mesh.task(net, driver, parent_sink);
    auto nested = mesh.task(net, driver, child_sink);
    const auto published = mesh.line({old, {3, 3}, parent});
    mesh.store(enclosing, published);
    const auto nested_path = mesh.line({at_current_placement ? old : selected, {5, 5}, child});
    mesh.finalize();

    auto &router = mesh.router;
    pnr::RouteDesign::ActiveRouteRequest parent_request(router, enclosing, true);
    std::string reason;
    const bool complete = router.moveUnfinishedTrunk(nested, nullptr, &reason);
    require(complete == at_current_placement && driver.coord == old &&
                router.routeTaskIsComplete(nested) == at_current_placement,
            "a nested trunk moved the driver of its enclosing route: " + reason);
    if (complete)
        expectPath(mesh.route(nested), nested_path);
    expectPath(mesh.route(enclosing), published);
    require(router.routeTaskIsComplete(enclosing) && router.fanout_route_todo.empty(),
            "the published parent route must remain complete during recursive routing");
    mesh.audit();
}

// Keep an enclosing route's driver placed when a nested input cannot Ground there.
// Used by case82() for both Moving destinations and the Moving Trunks sink fallback.
void checkPublishedDriverAsSink(bool backward)
{
    Mesh mesh;
    const Coord upstream{0, 4}, old{9, 3}, selected{4, 4}, parent{9, 8};
    auto &source = mesh.cell(upstream, "upstream", {{"O", true}});
    auto &driver = mesh.cell(old, "driver", {{"I0", false}, {"O", true}}, true);
    auto &load = mesh.cell(parent, "parent_sink", {{"I0", false}});
    source.outline.fixed = true;
    mesh.packable(selected);
    auto &net = mesh.net(driver, "O", load, "I0", "published_output");
    const auto enclosing = mesh.task(net, driver, load);
    auto &input = mesh.net(source, "O", driver, "I0", "nested_input");
    auto nested = mesh.task(input, source, driver);
    const auto published = mesh.line({old, {9, 6}, parent});
    mesh.store(enclosing, published);
    mesh.line({upstream, {2, 4}, selected});
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    pnr::RouteDesign::ActiveRouteRequest parent_request(router, enclosing, true);
    std::string reason;
    const bool complete = backward
        ? router.moveUnfinishedTrunk(nested, nullptr, &reason)
        : router.moveSinkAndReconnect(nested, nullptr, &nested, &reason);
    require(!complete && driver.coord == old && !router.routeTaskIsComplete(nested),
            "a nested input moved the driver of its enclosing route: " + reason);
    expectPath(mesh.route(enclosing), published);
    require(router.routeTaskIsComplete(enclosing) && router.pending_route_todo.empty(),
            "the nested input disturbed the enclosing route");
    mesh.audit();
}

// Resolve a saved logical driver to its current physical source before Moving.
// Used by case82() to cover a task retained across source legalization.
// Check that rejecting a nested placement leaves logical tasks using their restored physical output.
// Called by case82() before checking the driver's displaced output.
void checkRetargetedSource()
{
    Mesh mesh;
    const Coord physical_tile{2, 4}, sink{8, 4};
    auto &logical = mesh.cell({0, 6}, "logical_driver", {{"O", true}});
    auto &physical = mesh.cell(physical_tile, "physical_driver", {{"O", true}});
    auto &load = mesh.cell(sink, "sink", {{"I0", false}});
    auto &signal = mesh.net(physical, "O", load, "I0", "retargeted");
    auto task = mesh.task(signal, logical, load);
    auto &sources = mesh.router.source_endpoint_retargets;
    const auto key = pnr::sourceRouteKey(&logical, "O");
    const auto physical_key = pnr::sourceRouteKey(&physical, "O");
    sources.emplace(key, std::pair{&physical, std::string("O")});
    const auto proposed = mesh.line({physical_tile, {5, 4}, sink});
    mesh.finalize();

    {
        pnr::MovingRollback parent;
        pnr::MovingRollback::changingSourceRetarget(mesh.router, key);
        sources[key] = {&logical, "trial"};
        {
            pnr::MovingRollback child;
            pnr::MovingRollback::changingSourceRetarget(mesh.router, key);
            sources[key] = {&logical, "child"};
            child.restore();
            require(sources.at(key).second == "trial", "child lost the enclosing source mapping");
        }
        {
            pnr::MovingRollback child;
            pnr::MovingRollback::changingSourceRetarget(mesh.router, physical_key);
            sources[physical_key] = {&logical, "replacement"};
        }
        parent.restore();
        require(!sources.contains(physical_key) && sources.at(key).first == &physical,
                "rollback retained a new source mapping or lost the original one");
    }

    std::string reason;
    const bool complete = mesh.router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(complete, reason);
    require(task.from == &physical && mesh.router.routeTaskIsComplete(task),
            "the task retained its old source identity after Moving");
    expectPath(mesh.route(task), proposed);
    mesh.audit();
}

// Continue from a rejected current site to a reached replacement under one placement allowance.
// Called by case82() to check the same continuation handles the placed and relocated driver.
void checkCurrentDriverThenRelocate()
{
    Mesh mesh;
    const Coord current{2, 4}, selected{4, 6}, sink{7, 4}, upstream{2, 8};
    auto &driver = mesh.cell(current, "driver", {{"I0", false}, {"O", true}}, true);
    auto &input_driver = mesh.cell(upstream, "upstream", {{"O", true}});
    auto &load = mesh.cell(sink, "load", {{"I0", false}});
    input_driver.outline.fixed = load.outline.fixed = true;
    mesh.packable(selected);
    auto &trigger = mesh.net(driver, "O", load, "I0", "trigger");
    auto &input = mesh.net(input_driver, "O", driver, "I0", "input");
    auto task = mesh.task(trigger, driver, load);
    const auto refused = mesh.line({current, sink});
    const auto expected = mesh.line({selected, sink}, output_local, input_local, 1);
    const auto expected_input = mesh.line({upstream, selected});
    mesh.finalize();

    auto &router = mesh.router;
    router.route_suffix_depth_limit = 1;
    std::string reason;
    require(router.moveUnfinishedTrunk(task, nullptr, &reason), reason);
    require(driver.coord == selected && load.coord == sink,
            "the driver did not relocate after its original input failed to reconnect");
    // Identify rejection inside the shared placement continuation.
    // Called by any_of() to inspect the Moving decisions.
    require(std::ranges::any_of(router.failure_decisions, [&](const auto &decision)
    {
        return decision.contains("MOVING_DRIVER_RESUME net=\"" + task.net_name + "\" current_site=true");
    }), "the current driver rejection did not return to the reached-route search");
    // Distinguish a failed input reconnection from failure to reach or install the driver.
    // Called by any_of() on the saved decisions after the next placement succeeds.
    require(std::ranges::any_of(router.failure_decisions, [&](const auto &decision)
    {
        return decision.contains("MOVING_DRIVER_REJECT net=\"" + task.net_name + "\" site=(2,4)/") &&
               decision.contains("phase=reconnect reason=\"") && !decision.ends_with("reason=\"\"");
    }), "the rejected site must explain why the installed trunk could not keep its inputs");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(mesh.task(input, input_driver, driver)), expected_input);
    require(!mesh.tile(current).cb.src_busy.nodes.testBit(refused[1].jump) &&
            router.pending_route_todo.empty(),
            "the rejected driver candidate kept its Takeoff or queued an input");
    mesh.audit();
}

// Resume at the next driver site only when the rejected placement left the stage active.
// Called by case82() to check that rollback leaves the recursive slot search able to advance.
void checkCachedDriverAfterRollback(bool expire_after_rejection, size_t child_trials = 0)
{
    using Router = pnr::RouteDesign;
    Mesh mesh;
    const Coord current{4, 4}, refused{3, 4}, sink{7, 4}, next{1, 5};
    auto &driver = mesh.cell(current, "driver", {{"O", true}}, true);
    auto &load = mesh.cell(sink, "load", {{"I0", false}});
    mesh.packable(refused);
    mesh.packable(next);
    auto &signal = mesh.net(driver, "O", load, "I0", "cached_driver");
    auto task = mesh.task(signal, driver, load);
    mesh.line({refused, current, sink});
    mesh.line({current, {5, 5}, {6, 5}, sink}, output_local, input_local, 1);
    const auto expected = mesh.line({next, {2, 6}, {3, 6}, {5, 6}, sink}, output_local, input_local, 2);
    mesh.finalize();

    auto &router = mesh.router;
    Router::ActiveRouteRequest request(router, task, true);
    pnr::MovingRollback original(&router.active_route_request->cuts);
    pnr::MovingRollback::changing(task.net);
    pnr::MovingRollback::rememberStorage(task.to);
    std::vector<Coord> visited;
    // Restore the original placement when the first relocation cannot keep its inputs.
    // Called by driverMoving() after each complete trunk installation.
    const auto reconnect = [&](Router::MovedRouteConnections &)
    {
        visited.push_back(driver.coord);
        if (driver.coord == next)
            return true;
        original.restore();
        if (expire_after_rejection)
        {
            router.route_stage_deadline_enabled = true;
            router.route_stage_deadline = scalepnr::ElapsedClock::now() - std::chrono::seconds(1);
            require(router.routeStageSearchCancelled(), "the rejected site did not expire the stage");
        }
        return false;
    };
    Router::FinishDriverPlacement finish{reconnect, {}};
    auto &limit = pnr::route_detail::moving_depth_limit;
    const auto saved_limit = limit;
    // Restore the placement allowance for subsequent fixtures.
    // Called when checkCachedDriverAfterRollback() returns.
    const on_return restore_limit([&] { limit = saved_limit; });
    if (child_trials)
    {
        original.restartWithChildMoves();
        finish.child_pass = true;
        const Coord preferred = child_trials == 1 ? next : refused;
        finish.preferred_site = pnr::movingPlacementKey(preferred.x, preferred.y, 3);
        limit = child_trials;
    }

    Router::MovedRouteConnections connections;
    std::string reason;
    Route trace;
    std::ostringstream profile;
    // Trace in the original direction after an earlier pass changed the driver's position.
    // Called by the placement profile directly on cancellation or through runIsolatedMovingTrace().
    const auto move = [&]
    {
        return router.driverMoving(task, &reason, nullptr, nullptr, nullptr, connections, false,
            Router::DriverPlacementSearch::relocation_allowed, trace, nullptr, &finish,
            nullptr, std::pair{refused, 3});
    };
    // Keep the placement trace inside the normal routing deadline.
    // Called by profileDriverMove() while recording the backward probe count.
    const bool routed = profileDriverMove(task, profile, [&]
    {
        if (expire_after_rejection)
        {
            // The isolated helper throws on stage cancellation, which is the expected result here.
            // Distinguish an unexpected connection timeout from the injected stage deadline.
            // Called by the connection budget during the cancelled driver trace.
            const auto connection_timeout = +[](void *) {
                throw pnr::RouteSearchTimeout("connection expired before the placement was rejected");
            };
            pnr::RouteSearchBudget::Connection connection(connection_timeout, nullptr);
            return move();
        }
        return runIsolatedMovingTrace(router, task.net_name, move);
    });
    if (expire_after_rejection)
    {
        require(!routed && visited == std::vector<Coord>{refused},
                "the backward trace installed another driver site after the stage deadline");
        require(driver.coord == current && !router.routeTaskIsComplete(task),
                "deadline cancellation retained the rejected driver placement or trunk");
        mesh.audit();
        return;
    }
    if (child_trials == 1)
        require(routed && visited == std::vector<Coord>{next} && !pnr::MovingRollback::canMove(limit),
                "the child pass spent its last trial before the previously connected slot: " + reason);
    else
        require(routed && visited == std::vector<Coord>{refused, next}, "cached driver slot retried: " + reason);
    const std::string log = profile.str();
    const auto probe = log.find(" probes=", log.find(" fixed=0 "));
    require(probe != std::string::npos, "missing open driver placement probe count");
    const auto count = std::stoul(log.substr(probe + 8));
    require(count > 0 && count <= 16, "repeated driver probes after rollback: " + std::to_string(count));
    expectPath(mesh.route(task), expected);
    mesh.audit();
}

// Prove the required occupied Landing while keeping the other input on a free arrival.
// Called by case82() while checking incident routing for a relocated driver.
void checkFreeLandingDuringInputPreemption()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord old{0, 4}, selected{5, 4}, sink{9, 4};
    constexpr Coord first_source{3, 2}, second_source{6, 2};
    constexpr Coord other_source{7, 6}, other_sink{8, 8};
    constexpr int required_dst = 42, optional_dst = 40, free_dst = 44;
    auto &driver = mesh.cell(old, "moved_driver", {{"I0", false}, {"I1", false}, {"O", true}}, true);
    auto &sink_inst = mesh.cell(sink, "trigger_sink", {{"I0", false}});
    auto &first_driver = mesh.cell(first_source, "first_input", {{"O", true}});
    auto &second_driver = mesh.cell(second_source, "second_input", {{"O", true}});
    sink_inst.outline.fixed = first_driver.outline.fixed = second_driver.outline.fixed = true;
    mesh.packable(selected);

    auto &trigger_net = mesh.net(driver, "O", sink_inst, "I0", "trigger");
    auto trigger = mesh.task(trigger_net, driver, sink_inst);
    auto &first_net = mesh.net(first_driver, "O", driver, "I0", "input_needs_cut");
    const auto first = mesh.task(first_net, first_driver, driver);
    auto &second_net = mesh.net(second_driver, "O", driver, "I1", "input_has_free_dst");
    const auto second = mesh.task(second_net, second_driver, driver, "I1");

    const auto output = mesh.line({selected, sink});
    const auto required_jump = mesh.jump(first_source, selected, output_local, required_dst, 0, true);
    Route first_route{mesh.pin(first_source, output_local, true), required_jump};
    mesh.ground(first_route, selected, required_dst);
    const auto replaceable = occupyJump(mesh, required_jump);

    mesh.jump(second_source, selected, output_local, optional_dst, 0, true);
    mesh.arc(selected, CB_NODE_DST, optional_dst, CB_NODE_LOCAL, secondary_local);
    Route second_route{mesh.pin(second_source, output_local, true),
                       mesh.jump(second_source, selected, output_local, free_dst, 1, true)};
    mesh.ground(second_route, selected, free_dst, secondary_local);

    auto &owner_driver = mesh.cell(other_source, "other_transit_driver", {{"O", true}});
    auto &owner_sink = mesh.cell(other_sink, "other_transit_sink", {{"I0", false}});
    auto &owner_net = mesh.net(owner_driver, "O", owner_sink, "I0", "other_transit");
    const auto owner = mesh.task(owner_net, owner_driver, owner_sink);
    Route owner_route{mesh.pin(other_source, output_local, true),
                      mesh.jump(other_source, selected, output_local, optional_dst, 0, true),
                      mesh.jump(selected, other_sink, optional_dst, anchor_node, 0)};
    mesh.ground(owner_route, other_sink, anchor_node);
    mesh.finalize();
    mesh.store(owner, owner_route);

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    router.route_suffix_depth_limit = 1;
    std::string reason;
    require(router.moveUnfinishedTrunk(trigger, nullptr, &reason), reason);
    require(driver.coord == selected, "the driver missed the site with one required cut");
    expectPath(mesh.route(trigger), output);
    expectPath(mesh.route(first), first_route);
    expectPath(mesh.route(second), second_route);
    expectPath(mesh.route(replaceable.task), replaceable.bypass);
    expectPath(mesh.route(owner), owner_route);
    mesh.audit();
}

} // namespace

// Finish recursive inputs and connect feedback to an active driver in place.
// Used by runRoutingEngineRegression() for 8.2_moving_source_fix_inputs.
// Exercise input reconnection and driver placement rollback.
// Called by runRoutingEngineRegression() for 8.2_moving_source_fix_inputs.
void case82()
{
    checkCachedDriverAfterRollback(false);
    checkCachedDriverAfterRollback(true);
    checkCachedDriverAfterRollback(false, 1);
    checkCachedDriverAfterRollback(false, 2);
    checkRecursiveInputs();
    checkCurrentDriverThenRelocate();
    checkPackedInputReservations();
    checkFreeLandingDuringInputPreemption();
    checkActiveFeedbackDriver(true);
    checkActiveFeedbackDriver(false);
    checkRetargetedSource();
    checkDisplacedDriverOutput();
    checkPublishedSourceRemainsPlaced(false);
    checkPublishedSourceRemainsPlaced(true);
    checkPublishedDriverAsSink(false);
    checkPublishedDriverAsSink(true);
}

} // namespace routing_engines
