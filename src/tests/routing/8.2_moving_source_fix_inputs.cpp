#include "Mesh.h"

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
    const bool completed = m.router.moveInputSources(inputs, &reason);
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

// Keep a moved driver's former trunk as a Fanout task rooted at its new Takeoff.
// Used by case82() to check Moving Trunks' handoff of a disconnected output.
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
    Route branch{trunk[0], trunk[1], mesh.jump(fork, sibling, landing_node)};
    mesh.ground(branch, sibling, landing_node);
    mesh.finalize();

    std::string reason;
    const bool moved = mesh.router.moveUnfinishedTrunk(trigger, nullptr, &reason);
    require(moved, reason);
    expectPath(mesh.route(trigger), trunk);
    auto &fanouts = mesh.router.fanout_route_todo;
    require(driver.coord == selected && fanouts.size() == 1 &&
                fanouts.front().to == &consumer && fanouts.front().fanout &&
                !mesh.router.routeTaskIsComplete(displaced),
            "Moving must hand the former driver output to Fanouts");
    mesh.router.fanout_stage = true;
    require(mesh.router.routeFanoutTask(fanouts.front()), "Fanouts could not reconnect the former trunk");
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
    pnr::RouteDesign::BlockingRouteRepair parent_request(router, enclosing, true);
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
    pnr::RouteDesign::BlockingRouteRepair parent_request(router, enclosing, true);
    std::string reason;
    const bool complete = backward
        ? router.moveUnfinishedTrunk(nested, nullptr, &reason)
        : router.moveUnfinishedCell(nested, nullptr, &nested, &reason);
    require(!complete && driver.coord == old && !router.routeTaskIsComplete(nested),
            "a nested input moved the driver of its enclosing route: " + reason);
    expectPath(mesh.route(enclosing), published);
    require(router.routeTaskIsComplete(enclosing) && router.pending_route_todo.empty(),
            "the nested input disturbed the enclosing route");
    mesh.audit();
}

// Resolve a saved logical driver to its current physical source before Moving.
// Used by case82() to cover a task retained across source legalization.
void checkRetargetedSource()
{
    Mesh mesh;
    const Coord physical_tile{2, 4}, sink{8, 4};
    auto &logical = mesh.cell({0, 6}, "logical_driver", {{"O", true}});
    auto &physical = mesh.cell(physical_tile, "physical_driver", {{"O", true}});
    auto &load = mesh.cell(sink, "sink", {{"I0", false}});
    auto &signal = mesh.net(physical, "O", load, "I0", "retargeted");
    auto task = mesh.task(signal, logical, load);
    mesh.router.source_endpoint_retargets.emplace(
        pnr::sourceRouteKey(&logical, "O"), std::pair{&physical, std::string("O")});
    const auto proposed = mesh.line({physical_tile, {5, 4}, sink});
    mesh.finalize();

    std::string reason;
    const bool complete = mesh.router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(complete, reason);
    require(task.from == &physical && mesh.router.routeTaskIsComplete(task),
            "the task retained its old source identity after Moving");
    expectPath(mesh.route(task), proposed);
    mesh.audit();
}

} // namespace

// Finish recursive inputs and connect feedback to an active driver in place.
// Used by runRoutingEngineRegression() for 8.2_moving_source_fix_inputs.
void case82()
{
    checkRecursiveInputs();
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
