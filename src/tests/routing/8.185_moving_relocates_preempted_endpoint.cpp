#include "Mesh.h"
#include "MovingLimits.h"
#include "MovingRollback.h"
#include "RouteHelpers.h"
#include "RouteReplacementBudget.h"
#include "RouteTaskObserver.h"
#include "on_return.h"

namespace routing_engines
{
// Check rollback, the scope of a displaced endpoint move and the retry of a refused Landing.
// Called by case8185() for both ends of the occupied route.
static void relocatePreemptedEndpoint(bool output, bool reachable, bool reject_request,
                                      bool trace_request = false)
{
    using namespace fpga;
    Mesh mesh;
    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    const Coord start{1, 3}, relay{4, 3}, end{7, 3}, alternate{4, 6};
    const Coord other{4, 1};
    auto &source = mesh.cell(start, "owner_source", {{"O", true}}, output);
    auto &load = mesh.cell(end, "owner_input", {{"I0", false}}, !output);
    auto &net = mesh.net(source, "O", load, "I0", "owner");
    auto owner = mesh.task(net, source, load);
    auto original = mesh.line({start, relay, end});
    mesh.packable(alternate);
    Route replacement;
    if (reachable)
        replacement = output ? mesh.line({alternate, end}, output_local, input_local, 1)
                             : mesh.line({start, alternate}, output_local, input_local, 1);

    const Coord old_driver{1, 1};
    auto &from = mesh.cell(trace_request ? old_driver : output ? start : other,
                           "request_source", {{"O", true}}, trace_request);
    if (trace_request)
        mesh.packable(other);
    auto &to = mesh.cell(output ? other : end, "request_input", {{"I1", false}});
    auto &request_net = mesh.net(from, "O", to, "I1", "request");
    auto request = mesh.task(request_net, from, to, "I1");
    constexpr int second_output = 11;
    auto &tile = mesh.tile(start);
    tile.tile_type->pin_map.output_nodes[tile.getNodeNum("LUT6", "O", 3)].setBit(second_output);
    tile.cb_type->local_output_nodes.setBit(second_output);
    constexpr int other_dst = 42;
    Route path;
    if (output)
        path = mesh.line({start, relay, other}, second_output, secondary_local);
    else
    {
        path = {mesh.pin(other, output_local, true),
                mesh.jump(other, relay, output_local, other_dst, 0, true),
                mesh.jump(relay, end, other_dst)};
        mesh.ground(path, end, anchor_node, secondary_local);
    }
    mesh.finalize();
    mesh.store(owner, original);
    if (trace_request)
    {
        std::string why;
        pnr::RouteDesign::MovingConnectionFailure failure;
        const bool done = router.routeWithDriverMoving(request, nullptr, &why, nullptr, nullptr, nullptr, &failure);
        require(done, "driver trace failed to displace the occupied sink: " + why);
        require(from.coord == other && load.coord == alternate && router.routeTaskIsComplete(request) &&
                router.routeTaskIsComplete(owner), "nested relocation left an incomplete connection");
        expectPath(mesh.route(request), path);
        expectPath(mesh.route(owner), replacement);
        mesh.audit();
        return;
    }
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    pnr::MovingRollback enclosing(&active.cuts);
    const auto &jump = path[output ? 1 : 2];
    const RouteCutNode incoming{jump.from, CB_NODE_SRC, jump.jump};
    NodeMask arrivals;
    arrivals.setBit(jump.dst);
    bool endpoint_move_tried = false;
    // Share one opportunity for relocation across attempts on this contested JUMP.
    // Called by relocatePreemptedEndpoint() in both Moving passes.
    const auto preempt = [&](std::vector<RouteCutNode> *released)
    {
        if (output)
            return pnr::RouteDesign::preemptTakeoff(&router, jump, request, true, released, false, false, path);
        return router.preemptLandingTerminal(mesh.tile(end), secondary_local, arrivals, {}, request,
            {jump.dst}, released, true, path, &incoming, nullptr, &endpoint_move_tried).dst == jump.dst;
    };
    std::vector<RouteCutNode> releases;
    bool needs_children = false;
    enclosing.holdNeighbors(&needs_children);
    require(!preempt(&releases) && needs_children, "held search must request a child pass");
    enclosing.restartWithChildMoves();
    require(preempt(&releases) && !endpoint_move_tried, "preview hid or tried to move the occupied endpoint");
    require(pnr::commitPreparedRouteWithPreemption(path, releases), "the preview did not free the whole path");
    expectPath(mesh.route(owner), original);
    require(source.coord == start && load.coord == end, "preview moved an owner");
    if (reachable)
    {
        // Moving destinations must refuse another displacement without changing the owner.
        router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
        active.moving_preempted_endpoint = true;
        require(!preempt(nullptr), "started a nested endpoint displacement");
        active.moving_preempted_endpoint = false;
        router.route_progress_stage = pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
        endpoint_move_tried = false;
        expectPath(mesh.route(owner), original);
        using pnr::route_detail::RouteReplacementBudget;
        const RouteReplacementBudget budget(1);
        size_t unscoped = 0;
        RouteReplacementBudget::workLeft(unscoped) = 0;
        require(!preempt(nullptr), "exhausted replacement search started a recursive endpoint move");
        require(source.coord == start && load.coord == end, "exhaustion moved an owner");
        expectPath(mesh.route(owner), original);
        mesh.audit();
    }
    using namespace pnr::route_detail;
    bool observed_child = false;
    // Verify the active displacement and the fresh search allowance on entry to Moving.
    // Called by RouteTaskObserver during preemption of the owner.
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (!entering || task.net != &net || observed_child)
            return;
        size_t unused = 0;
        if (operation == "routeNetTask")
            require(RouteReplacementBudget::workLeft(unused) > 1, "placed search inherited the one-state parent budget");
        if (operation != "moveSinkAndReconnect" && operation != "routeWithDriverMoving")
            return;
        require(active.moving_preempted_endpoint, "child move lost its enclosing displacement");
        observed_child = true;
        const RouteReplacementBudget child(17);
        require(RouteReplacementBudget::workLeft(unused) == 17,
                "child relocation inherited the requester's replacement allowance");
    };
    const RouteTaskObserver::Callback callback = observe;
    const auto *previous = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore_observer([&] { RouteTaskObserver::current = previous; });
    const RouteReplacementBudget parent(1);
    // Trunks may need a second displacement. Its return must preserve the outer scope.
    active.moving_preempted_endpoint = reject_request;
    require(preempt(nullptr) == reachable, "unexpected endpoint replacement result");
    require(active.moving_preempted_endpoint == reject_request, "incorrect enclosing displacement after return");
    active.moving_preempted_endpoint = false;
    size_t unused = 2;
    require(observed_child && RouteReplacementBudget::workLeft(unused) <= 1,
            "the endpoint move did not restore its caller's remaining work");
    if (!output && !reachable)
    {
        require(endpoint_move_tried, "failed sink relocation was forgotten");
        observed_child = false;
        RouteReplacementBudget::workLeft(unused) = 1;
        require(!preempt(nullptr) && !observed_child, "same Landing repeated a failed relocation");
    }
    if (reachable)
    {
        require(source.coord == (output ? alternate : start) && load.coord == (output ? end : alternate),
                "wrong endpoint moved");
        expectPath(mesh.route(owner), replacement);
        if (reject_request)
            enclosing.restore();
        else
        {
            mesh.store(request, path);
            require(router.routeTaskIsComplete(request), "requester never took the released JUMP");
        }
    }
    if (!reachable || reject_request)
    {
        require(source.coord == start && load.coord == end, "failed attempt changed placement");
        expectPath(mesh.route(owner), original);
    }
    require(router.routeTaskIsComplete(owner), "lost the displaced connection");
    mesh.audit();
}

// Check that a successful child move cannot invalidate a retained branch point.
// Called by case8185() for a Landing that needs an occupied final JUMP.
static void relocateWhileJoiningRetainedBranch()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_preemption_enabled = router.fanout_preemption_enabled = true;

    constexpr Coord start{1, 3}, relay{4, 3}, end{7, 3}, alternate{4, 6};
    constexpr Coord driver_at{4, 1}, sibling_at{2, 5};
    constexpr int retained_dst = 42;
    auto &source = mesh.cell(start, "owner_source", {{"O", true}}, false);
    auto &load = mesh.cell(end, "owner_input", {{"I0", false}}, true);
    auto &owner_net = mesh.net(source, "O", load, "I0", "owner");
    auto owner = mesh.task(owner_net, source, load);
    auto occupied = mesh.line({start, relay, end});
    mesh.packable(alternate);
    const auto replacement = mesh.line({start, alternate}, output_local, input_local, 1);

    auto &driver = mesh.cell(driver_at, "branch_source", {{"O", true}});
    auto &sibling = mesh.cell(sibling_at, "branch_sibling", {{"I0", false}});
    auto &sink = mesh.cell(end, "branch_sink", {{"I1", false}});
    auto &signal = mesh.net(driver, "O", sibling, "I0", "signal");
    mesh.net(driver, "O", sink, "I1", "signal");
    auto seed = mesh.task(signal, driver, sibling);
    auto branch = mesh.task(signal, driver, sink, "I1");
    branch.fanout = true;
    Route trunk{mesh.pin(driver_at, output_local, true),
                mesh.jump(driver_at, relay, output_local, retained_dst, 0, true),
                mesh.jump(relay, sibling_at, retained_dst)};
    mesh.ground(trunk, sibling_at, anchor_node);
    Route path{trunk[0], trunk[1], mesh.jump(relay, end, retained_dst)};
    mesh.ground(path, end, anchor_node, secondary_local);
    mesh.finalize();
    const size_t seed_index = mesh.store(seed, trunk);
    mesh.store(owner, occupied);

    pnr::RouteDesign::ActiveRouteRequest active(router, branch, true);
    pnr::MovingRollback enclosing(&active.cuts);
    std::vector<Route> old_storage;
    // Transfer the retained binding to another slot while its child is moving.
    // Called by RouteTaskObserver when Moving enters the displaced owner.
    const auto move_storage = [&](const Task &task, std::string_view, bool entering)
    {
        if (!entering || task.net != &owner_net || !old_storage.empty())
            return;
        // Keep the old allocation readable so a stale pointer gives a deterministic wrong fork.
        old_storage.swap(sibling.wires);
        auto &binding = signal.routes.at(seed_index);
        sibling.wires.resize(old_storage.size());
        binding.route_index = sibling.wires.size();
        sibling.wires.push_back(old_storage.front());
        old_storage.front()[1].dst = retained_dst + 1;
    };
    const RouteTaskObserver::Callback callback = move_storage;
    const auto *previous = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = previous; });
    const bool done = traceMovingConnection(router, branch, true);
    require(!old_storage.empty(), "the displaced owner did not enter Moving");
    require(done && active.finish(done), "retained Landing failed after moving the owner");
    require(signal.routes.at(seed_index).route_index != 0, "the child did not change the route slot");
    const auto &fork = mesh.route(branch).front();
    require(fork.type == Wire::WIRE_FORK && fork.to == relay &&
            fork.to_node_type == CB_NODE_DST && fork.to_node == retained_dst,
            "the new branch read the obsolete route storage after child Moving");
    expectPath(mesh.route(seed), trunk);
    expectPath(mesh.route(branch), path);
    expectPath(mesh.route(owner), replacement);
    mesh.audit();
}

// Share one Takeoff relocation across the direct site and a second reachable sink site.
// Called by case8185() with and without a route for the displaced driver.
static void placeSinkWithOccupiedTakeoff(bool reachable)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_preemption_enabled = router.fanout_preemption_enabled = true;
    constexpr Coord start{1, 3}, relay{4, 3}, end{7, 3}, alternate{4, 6}, old{7, 1};
    auto &owner = mesh.cell(start, "owner", {{"O", true}}, true);
    auto &load = mesh.cell(end, "load", {{"I0", false}});
    auto &net = mesh.net(owner, "O", load, "I0", "owner_net");
    auto victim = mesh.task(net, owner, load);
    const auto original = mesh.line({start, relay, end});
    mesh.packable(alternate);
    Route replacement;
    if (reachable)
        replacement = mesh.line({alternate, end}, output_local, input_local, 1);

    auto &driver = mesh.cell(start, "request_driver", {{"O", true}}, false, "LUT6", 11);
    auto &sink = mesh.cell(old, "request_sink", {{"I0", false}}, true);
    auto &request_net = mesh.net(driver, "O", sink, "I0", "request");
    auto request = mesh.task(request_net, driver, sink);
    constexpr int other_output = 11;
    auto &tile = mesh.tile(start);
    tile.tile_type->pin_map.output_nodes[tile.getNodeNum("LUT6", "O", 11)].setBit(other_output);
    tile.cb_type->local_output_nodes.setBit(other_output);
    mesh.packable(relay);
    const auto expected = mesh.line({start, relay}, other_output);
    if (!reachable)
    {
        constexpr Coord second{4, 2};
        mesh.packable(second);
        mesh.jump(relay, second, anchor_node);
        mesh.arc(second, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, input_local);
    }
    mesh.finalize();
    mesh.store(victim, original);
    size_t moves = 0;
    // Count every child driver move, including any discarded during placement.
    // Called by RouteTaskObserver inside moveSinkAndReconnect().
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (entering && task.net == &net && operation == "routeWithDriverMoving")
            ++moves;
    };
    const RouteTaskObserver::Callback callback = observe;
    const auto *previous = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = previous; });
    std::string reason;
    const bool done = router.moveSinkAndReconnect(request, nullptr, &request, &reason);
    if (!reachable)
    {
        require(moves == 1 && !done && !router.routeTaskIsComplete(request),
                std::format("expected one failed driver relocation for both sink sites, got {}", moves));
        require(sink.coord == old && owner.coord == start,
                "the fixed retrace failed to restore both placements");
        expectPath(mesh.route(victim), original);
        mesh.audit();
        return;
    }
    require(done && sink.coord == relay && owner.coord == alternate,
            "failed to place sink through occupied Takeoff: " + reason + " moves=" + std::to_string(moves));
    require(moves == 1, "duplicate Takeoff owner moves: " + std::to_string(moves));
    expectPath(mesh.route(victim), replacement);
    expectPath(mesh.route(request), expected);
    mesh.audit();
}

// Check recursive endpoint replacement, the fixed retrace and the resulting fork.
// Called by runRoutingEngineRegression() for 8.185_moving_relocates_preempted_endpoint.
// The two orientations have different placement and routing callbacks.
void case8185()
{
    placeSinkWithOccupiedTakeoff(true);
    placeSinkWithOccupiedTakeoff(false);
    relocateWhileJoiningRetainedBranch();
    relocatePreemptedEndpoint(false, true, false, true);
    for (bool output : {false, true})
    {
        relocatePreemptedEndpoint(output, true, false);
        relocatePreemptedEndpoint(output, false, false);
        relocatePreemptedEndpoint(output, true, true);
    }
}
} // namespace routing_engines
