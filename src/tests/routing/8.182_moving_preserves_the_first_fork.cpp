#include "RouteMoving.h"
#include "Mesh.h"
#include "FastSearch.h"
#include "RouteFork.h"
#include "MovedSourceTrunks.h"
#include "FinishDriverPlacement.h"
#include "MovingRollback.h"
#include "MovingLimits.h"

namespace routing_engines
{
// Fill the reverse search with parallel paths disconnected from the new driver.
// Called by checkMovedFork() and checkSplitForkOrder().
// Each lane needs its own JUMPs and Crossbar edges to the preceding lanes.
static void addReverseLanes(Mesh &mesh, fpga::Coord old, int exit_src)
{
    using namespace fpga;
    constexpr int lanes = 12;
    for (int col = 6; col < old.x; ++col)
        for (int lane = 0; lane < lanes; ++lane)
        {
            auto jump = mesh.jump({col, 4}, {col + 1, 4}, 70, 70 + lane, lane);
            for (int entry = 1; entry < lanes; ++entry)
                mesh.arc({col, 4}, CB_NODE_DST, 70 + entry, CB_NODE_SRC, jump.jump);
            if (col + 1 == old.x)
                mesh.arc(old, CB_NODE_DST, 70 + lane, CB_NODE_SRC, exit_src);
        }
}

// Count the backward accessibility check and both directions of trunk routing.
// Called by checkRepeatedOutputFailure(), checkMovedFork() and checkSplitForkOrder().
static std::uint64_t outputReconnectionWork()
{
    return work(Engine::moving_trunk) + work(Engine::forward_join) + work(Engine::backward_join);
}

// Exclude a failed driver packing from the second pass even when the first had trials to spare.
// Called by checkMovedFork() with a blocked fork and a third unreachable load.
static void checkRepeatedOutputFailure(Mesh &mesh, Task &task)
{
    using Router = pnr::RouteDesign;
    auto &router = mesh.router;
    Router::ActiveRouteRequest request(router, task, true);
    pnr::MovingRollback original(&request.cuts);
    pnr::MovingRollback::changing(task.net);
    pnr::MovingRollback::rememberStorage(task.to);
    // Reject any attempt to commit the disconnected driver.
    // Called by driverMoving() only if it incorrectly accepts this placement.
    const auto reconnect = [](Router::MovedRouteConnections &) -> bool
    {
        throw std::runtime_error("an unreachable output tree allowed incident routing");
    };
    Router::FinishDriverPlacement finish{reconnect, {}};
    // Trace toward the disconnected slot with the current placement policy.
    // Called by checkRepeatedOutputFailure() before and after enabling child moves.
    const auto trace = [&]
    {
        Router::MovedRouteConnections connections;
        std::string reason;
        Route path;
        require(!router.driverMoving(task, &reason, nullptr, nullptr, nullptr, connections, false,
                    Router::DriverPlacementSearch::relocation_allowed, path, nullptr, &finish),
                "the new placement disconnected both sinks");
    };
    const auto before = outputReconnectionWork();
    trace();
    const auto first_work = outputReconnectionWork() - before;
    require(finish.rejected_outputs.size() == 1, "expected one failed output plan");
    original.restore();
    router.move_tried_placements.clear();
    original.restartWithChildMoves();
    finish.child_pass = true;
    const auto &prior = finish.rejected_outputs.front();
    auto other = prior.packing;
    require(!other.empty(), "missing the driver packing");
    ++other.front().pos;
    require(!finish.rejected(prior.tile, other) &&
            !finish.rejected(&mesh.tile(task.from->coord), prior.packing),
            "rejected a different slot or Tile");
    const auto restart = outputReconnectionWork();
    trace();
    const auto retry_work = outputReconnectionWork() - restart;
    require(retry_work < first_work, "output checks took " + std::to_string(first_work) +
            " states with neighbors held and " + std::to_string(retry_work) + " with child moves");
    const auto limit = pnr::route_detail::moving_depth_limit;
    const auto remaining = pnr::MovingRollback::remainingPlacements(limit);
    require(remaining == limit, "the failed packing consumed " + std::to_string(limit - remaining) +
            " new placement trials after restoring the same fork");
    original.restore();
}

enum class ForkApproach
{
    ordinary, repeated_fork, typed_relay, dense_direct, dense_two_jumps, distant_fork, winding_fork, outside_corridor
};

// Check fork ownership, search bounds and depth for short, winding and disconnected routes.
// Called by case8182().
// The dense case needs separate JUMP lanes and independent electrical connections at each Tile.
static void checkMovedFork(bool backward, bool move_owner, bool blocked, bool reuse_exit = false,
                           ForkApproach approach = ForkApproach::ordinary)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    const bool upstream_jump = approach == ForkApproach::dense_two_jumps;
    const bool winding = approach == ForkApproach::winding_fork;
    const bool distant = winding || approach == ForkApproach::distant_fork;
    const bool dense_reverse = approach == ForkApproach::dense_direct || upstream_jump || distant;
    const bool typed_relay = approach == ForkApproach::typed_relay;
    const int x = distant ? 26 : dense_reverse ? 16 : 2;
    const bool outside = approach == ForkApproach::outside_corridor;
    Mesh mesh(outside ? 34 : x + 8, 10);
    const bool nearby_disconnected = dense_reverse && blocked;
    const Coord old{x, 4}, placed = nearby_disconnected ? Coord{12, 3} : dense_reverse ? Coord{1, 4} : Coord{3, 3},
                fork{x + 1, 4}, left{x + 1, 6}, right{x + 3, 4};
    auto &driver = mesh.cell(old, "driver", {{"O", true}}, blocked && backward);
    auto &a = mesh.cell(left, "first", {{"I0", false}});
    auto &b = mesh.cell(right, "second", {{"I0", false}});
    auto &net = mesh.net(driver, "O", a, "I0", "shared");
    mesh.net(driver, "O", b, "I0", "shared");
    const auto first = mesh.task(net, driver, a);
    const auto second = mesh.task(net, driver, b);
    Route original = upstream_jump ? mesh.line({old, {x, 5}, fork, left})
                                   : mesh.line({old, fork, left});
    Route tail{mesh.jump(fork, right, anchor_node)};
    tail.front().pos = ROUTE_POS_FORK;
    tail.front().owns_dst = false;
    mesh.ground(tail, right, anchor_node);
    // Route each lane back to the first Tile without reaching the retained fork.
    // Called by checkMovedFork() for the nearby and distant Takeoff tests.
    const auto loop_lanes = [&](Coord start, int width, int lanes)
    {
        for (int i = 0; i < width; ++i)
        {
            const Coord from{start.x + i, start.y}, to{start.x + (i + 1) % width, start.y};
            for (int lane = 0; lane < lanes; ++lane)
            {
                const auto jump = mesh.jump(from, to, 90, 90 + lane, lane);
                for (int entry = 1; entry < lanes; ++entry)
                    mesh.arc(from, CB_NODE_DST, 90 + entry, CB_NODE_SRC, jump.jump);
            }
        }
    };
    if (nearby_disconnected)
    {
        addReverseLanes(mesh, old, original[1].jump);
        mesh.jump(placed, {12, 2}, output_local, 90, 0, true);
        loop_lanes({12, 2}, 6, 8);
    }
    else if (dense_reverse)
    {
        if (!winding)
            addReverseLanes(mesh, old, original[1].jump);
        if (winding)
        {
            mesh.jump(placed, {0, 4}, output_local, 44, 0, true, 77);
            mesh.jump({0, 4}, {6, 6}, 44, 44);
        }
        else
            mesh.jump(placed, {6, 6}, output_local, 44, 0, true);
        mesh.jump({6, 6}, {11, 6}, 44, 44);
        mesh.jump({11, 6}, {16, 6}, 44, 44);
        if (distant)
        {
            mesh.jump(placed, {2, 4}, output_local, 90, 0, true);
            if (winding)
            {
                // The straight first exit eventually reaches the same fork after three traversals.
                for (int col = 2; col < x; ++col)
                    mesh.jump({col, 4}, {col + 1, 4}, 90, 90);
                mesh.jump(old, {x, 3}, 90, 90);
                for (int col = x; col > 2; --col)
                    mesh.jump({col, 3}, {col - 1, 3}, 90, 90);
                mesh.jump({2, 3}, {2, 2}, 90, 90);
                for (int col = 2; col < x; ++col)
                    mesh.jump({col, 2}, {col + 1, 2}, 90, 90);
                mesh.jump({x, 2}, old, 90, 91);
                mesh.arc(old, CB_NODE_DST, 91, CB_NODE_SRC, original[1].jump);
            }
            else
                loop_lanes({1, 4}, 3, 4);
            mesh.jump({16, 6}, {21, 6}, 44, 44);
            mesh.jump({21, 6}, {26, 6}, 44, 44);
        }
        mesh.jump({x, 6}, old, 44, 44);
        mesh.arc(old, CB_NODE_DST, 44, CB_NODE_SRC, original[1].jump);
    }
    else if (approach == ForkApproach::repeated_fork)
    {
        // The seven-JUMP prefix enters the fork a fourth time at the exact DST.
        mesh.jump(placed, fork, output_local, 70, 0, true);
        mesh.jump(fork, {3, 5}, 70);
        mesh.jump({3, 5}, fork, anchor_node, 71);
        mesh.jump(fork, {4, 4}, 71);
        mesh.jump({4, 4}, fork, anchor_node, 72);
        mesh.jump(fork, {4, 3}, 72);
        mesh.jump({4, 3}, fork, anchor_node);

        // Leaving from DST 71 along the longer path keeps the final visit legal.
        mesh.jump(fork, {2, 3}, 71);
        mesh.jump({2, 3}, {1, 3}, anchor_node);
        mesh.jump({1, 3}, {1, 4}, anchor_node);
        mesh.jump({1, 4}, {1, 5}, anchor_node);
        mesh.jump({1, 5}, {2, 5}, anchor_node);
        mesh.jump({2, 5}, fork, anchor_node);
    }
    else if (reuse_exit)
    {
        // The old SRC is the only predecessor of the fork, now fed by another DST.
        mesh.jump(placed, old, output_local, 44, 0, true);
        if (typed_relay)
        {
            mesh.arc(old, CB_NODE_DST, 44, CB_NODE_LOCAL, 45);
            mesh.arc(old, CB_NODE_LOCAL, 45, CB_NODE_SRC, original[1].jump);
        }
        else
            mesh.arc(old, CB_NODE_DST, 44, CB_NODE_SRC, original[1].jump);
    }
    else if (blocked)
        mesh.jump(placed, {4, 3}, output_local, 45, 0, true);
    else
        mesh.jump(placed, fork, output_local, anchor_node, 0, true);
    if (outside)
    {
        // The fork and new output are at x=3. No legal JUMP reaches x=26,
        // where the incoming path opens onto more than fifty free nodes.
        mesh.arc(old, CB_NODE_DST, 70, CB_NODE_SRC, original[1].jump);
        for (int col = 2; col < 26; col += 6)
            mesh.jump({col + 6, 4}, {col, 4}, 70, 70);
        for (int col = 27; col <= 32; ++col)
            for (int lane = 0; lane < 12; ++lane)
                mesh.jump({col, 4}, {col - 1, 4}, 70, 70, lane);
        mesh.jump({26, 3}, {26, 4}, output_local, 70, 0, true);
    }
    Task trigger;
    if (blocked && backward && !nearby_disconnected)
    {
        mesh.packable(placed);
        auto &load = mesh.cell({4, 3}, "trigger", {{"I0", false}});
        mesh.net(driver, "O", load, "I0", "shared");
        trigger = mesh.task(net, driver, load);
        mesh.arc({4, 3}, CB_NODE_DST, 45, CB_NODE_LOCAL, input_local);
    }
    mesh.finalize();
    if (outside)
    {
        auto index = mesh.router.backwardResolveIndex(fork, 34);
        NodeMask target;
        target.setBit(anchor_node);
        pnr::RouteStartNodes starts{{&mesh.tile(placed), output_local, CB_NODE_LOCAL}};
        size_t remaining = 200;
        require(!pnr::fastSearchCanReachStart(index, mesh.tile(fork), CB_NODE_DST, target, starts,
                    remaining, [] { return false; }, placed) && remaining > 150,
                "the fork proof entered lanes outside the only Takeoff's reach");
        starts.emplace_back(&mesh.tile({26, 3}), output_local, CB_NODE_LOCAL);
        remaining = 200;
        require(pnr::fastSearchCanReachStart(index, mesh.tile(fork), CB_NODE_DST, target, starts,
                    remaining, [] { return false; }, placed) && remaining > 0,
                "the fork proof excluded a second mapped Takeoff outside the first one's reach");
    }
    mesh.store(first, original);
    const auto &live = mesh.route(first);
    Route follower(live.begin(), live.begin() + (upstream_jump ? 3 : 2));
    for (auto &wire : follower)
    {
        wire.shared = true;
        wire.owns_anchor = false;
    }
    require(pnr::commitPreparedRoute(tail), "cannot install follower");
    fillTilePinEndpoint(tail.back(), b, "I0", TILE_PIN_INPUT);
    follower.insert(follower.end(), tail.begin(), tail.end());
    b.wires.push_back(follower);
    const size_t id = attachNetRoute(net, b, 0, &driver, &b, "O", "I0", second.net_name);
    registerNetRouteTiles(net, b.wires[0], id);
    mesh.audit();

    driver.coord = placed;
    driver.tile.set(static_cast<Referable<Tile> *>(&mesh.tile(placed)));
    pnr::MovedSourceTrunks plan;
    const auto before = outputReconnectionWork();
    const auto backward_before = work(Engine::backward_join);
    const auto forward_before = work(Engine::forward_join);
    const bool ready = plan.planReconnections(mesh.router, {&net}, {&driver}, backward);
    if (blocked && backward && !nearby_disconnected)
    {
        require(work(Engine::forward_join) == forward_before,
                "Moving searched from the driver after exhausting the incoming paths to the fork");
        require(work(Engine::backward_join) > backward_before,
                "Moving did not check the incoming paths to the retained DST");
    }
    if (upstream_jump)
    {
        require(work(Engine::forward_join) == forward_before,
                "Moving traced a disconnected Takeoff instead of exhausting the released trunk");
        require(outputReconnectionWork() - before < full_search_states_per_hop,
                "the isolated trunk consumed the allowance for the next fork");
    }
    else if (nearby_disconnected)
    {
        const size_t spent = work(Engine::forward_join) - forward_before;
        require(spent > 0 && spent <= full_search_states_per_hop,
                "nearby disconnected fork spent " + std::to_string(spent) + " Takeoff states");
    }
    else if (dense_reverse && !distant)
    {
        require(work(Engine::backward_join) - backward_before == fixed_trace_budget / 4 &&
                work(Engine::forward_join) > forward_before,
                "the bounded backward check must leave the reachable fork open for forward search");
        require(outputReconnectionWork() - before < fixed_trace_budget,
                "the driver could reach the fork directly but the search explored the dead lanes");
    }
    require(ready != blocked, backward ? "backward trunk proof" : "forward trunk proof");
    if (blocked)
    {
        driver.coord = old;
        driver.tile.set(static_cast<Referable<Tile> *>(&mesh.tile(old)));
        if (backward && !nearby_disconnected)
            checkRepeatedOutputFailure(mesh, trigger);
        expectPath(mesh.route(first), original);
        expectPath(mesh.route(second), follower);
        mesh.audit();
        return;
    }
    require(plan.trunks.size() == 1 && plan.retained.size() == 2, "both destinations share a fork");
    plan.install();
    std::vector<Task> affected;
    mesh.router.unrouteSourceTree(net, &driver, "O", affected, false, true, false, &plan);
    require(affected.empty(), "neither preserved fanout needs a new route");
    require(mesh.router.routeTaskIsComplete(first) && mesh.router.routeTaskIsComplete(second),
            "both fanouts must remain connected");
    require(mesh.tile(old).cb.src_busy.nodes.testBit(original[1].jump) == reuse_exit,
            "the old SRC lease must match the new trunk");
    require(!mesh.tile(old).cb.local_busy.nodes.testBit(output_local), "stale output LOCAL");
    if (winding)
        require(mesh.route(first)[1].to == Coord{0, 4},
                "the long straight approach hid the eight-JUMP route to the retained fork");
    if (typed_relay)
    {
        const auto &route = mesh.route(first);
        require(route.size() > 2 && route[1].type == Wire::WIRE_CROSSBAR &&
                    route[1].dst == 44 && route[1].owns_anchor &&
                    route[2].type == Wire::WIRE_ROUTE_EDGE && !route[2].owns_from,
                "the compact JUMP must own the DST used by the LOCAL relay");
    }
    require(mesh.route(first).front().from == placed &&
            mesh.route(second).size() == tail.size() + 1 &&
            mesh.route(second).front().type == Wire::WIRE_FORK &&
            mesh.route(second).front().to == fork &&
            mesh.route(second).front().to_node_type == CB_NODE_DST &&
            mesh.route(second).front().to_node == anchor_node,
            "only the first route may store the replacement trunk");
    mesh.audit();

    driver.coord = old;
    driver.tile.set(static_cast<Referable<Tile> *>(&mesh.tile(old)));
    pnr::MovedSourceTrunks again;
    require(again.planReconnections(mesh.router, {&net}, {&driver}, backward) && again.retained.size() == 2,
            "the next move must find the tree through its fork");
    again.install();
    if (typed_relay)
        require(!mesh.tile(old).cb.dst_busy.nodes.testBit(44) &&
                    !mesh.tile(old).cb.local_busy.nodes.testBit(45),
                "returning the driver left its intermediate DST or LOCAL busy");
    require(mesh.route(first).front().from == old && mesh.route(second).size() == tail.size() + 1,
            "returning to the old driver must replace only the owner path");
    mesh.audit();

    if (reuse_exit)
    {
        require(unrouteNetRoute(net, 0), "remove the current trunk owner");
        require(mesh.route(first).empty() && mesh.route(second).front().from == old &&
                mesh.router.routeTaskIsComplete(second), "owner deletion disconnected the remaining branch");
        mesh.audit();
        require(unrouteNetRoute(net, id), "remove the final branch");
        require(!mesh.tile(fork).cb.dst_busy.nodes.testBit(anchor_node), "the last removal leaked the fork");
        mesh.audit();
        return;
    }

    const auto &kept = move_owner ? second : first;
    const auto &moved = move_owner ? first : second;
    require(invalidateMovedSinkRoutes({{&net, move_owner ? 0u : id}}), "detach moved input");
    const auto &prefix = mesh.route(moved);
    require(prefix.size() == 1 && prefix.front().type == Wire::WIRE_FORK &&
            prefix.front().to == fork && prefix.front().to_node == anchor_node &&
            mesh.route(kept).front().from == old,
            "the survivor must own the trunk and the moved input must retain only its fork");
    Tile *start = nullptr;
    int dst = -1;
    std::string name;
    require(pnr::partialRouteEndpoint(prefix, start, dst, name) &&
            start == &mesh.tile(fork) && dst == anchor_node &&
            movingConnectedPrefixSize(net.routes[move_owner ? 0 : id]) == 1,
            "the retained reference must be a usable Moving start");
    require(mesh.router.routeTaskIsComplete(kept) && !mesh.router.routeTaskIsComplete(moved),
            "only the moved sink should need routing");
    mesh.audit();
}

// Reconnect three loads after proving the original fork unreachable, even after a STEP cutoff.
// Called by case8182().
// The dead path needs distinct physical JUMPs to carry the forward search past one STEP.
static void checkSplitForkOrder(bool dense_reverse, bool separate_exit = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(dense_reverse ? 22 : 10, 10);
    const int x = dense_reverse ? 16 : 2;
    const Coord old{x, 4}, placed{dense_reverse ? 1 : 5, 3}, fork{x + 1, 4}, left{x + 1, 6},
                right{x + 3, 4}, shared{x + 4, 4}, far{x + 5, 4}, near{x + 4, 5};
    auto &driver = mesh.cell(old, "driver", {{"O", true}});
    auto &a = mesh.cell(left, "first", {{"I0", false}});
    auto &b = mesh.cell(far, "second", {{"I0", false}});
    auto &c = mesh.cell(near, "third", {{"I0", false}});
    auto &net = mesh.net(driver, "O", a, "I0", "split");
    mesh.net(driver, "O", b, "I0", "split");
    mesh.net(driver, "O", c, "I0", "split");
    const auto first = mesh.task(net, driver, a);
    const auto second = mesh.task(net, driver, b);
    const auto third = mesh.task(net, driver, c);
    auto owner = mesh.line({old, fork, left});
    Route pair{mesh.jump(fork, right, anchor_node),
               mesh.jump(right, shared, anchor_node), mesh.jump(shared, far, anchor_node)};
    Route child{mesh.jump(shared, near, anchor_node)};
    for (auto *branch : {&pair, &child})
    {
        branch->front().pos = ROUTE_POS_FORK;
        branch->front().owns_dst = false;
        mesh.ground(*branch, branch->back().to, anchor_node);
    }
    if (dense_reverse)
    {
        addReverseLanes(mesh, old, owner[1].jump);
        mesh.jump(placed, {6, 3}, output_local, 44, 0, true);
        mesh.jump({6, 3}, {11, 3}, 44, 44);
        mesh.jump({11, 3}, {16, 3}, 44, 44);
        mesh.jump({16, 3}, right, 44, anchor_node);
        if (!separate_exit)
        {
            // The original fork is 16 Tiles away. A 24-JUMP cutoff says
            // nothing about whether the incoming lanes reach this driver.
            mesh.jump(placed, {1, 1}, output_local, 90, 0, true);
            for (int col = 1; col < 20; ++col)
                mesh.jump({col, 1}, {col + 1, 1}, 90, 90);
            mesh.jump({20, 1}, {20, 2}, 90, 90);
            for (int col = 20; col > 14; --col)
                mesh.jump({col, 2}, {col - 1, 2}, 90, 90);
        }
    }
    else
        mesh.jump(placed, right, output_local, anchor_node, 0, true);
    if (separate_exit)
    {
        // The first reconnected tree has no path to the isolated leaf.
        // Only a new Takeoff can reach it, despite the dense incoming lanes.
        mesh.jump(placed, {6, 6}, output_local, 45, 0, true);
        mesh.jump({6, 6}, {11, 6}, 45, 45);
        mesh.jump({11, 6}, {16, 6}, 45, 45);
        mesh.jump({16, 6}, left, 45, anchor_node);
    }
    else
        mesh.jump(shared, left, anchor_node);
    mesh.finalize();
    mesh.store(first, owner);
    mesh.store(second, pair);
    mesh.store(third, child);
    for (auto *sink : {&b, &c})
    {
        auto &route = sink->wires.front();
        route.insert(route.begin(), routeFork(route.front().from, CB_NODE_DST, anchor_node));
    }
    mesh.audit();

    driver.coord = placed;
    driver.tile.set(static_cast<Referable<Tile> *>(&mesh.tile(placed)));
    pnr::MovedSourceTrunks plan;
    const auto before = outputReconnectionWork();
    const bool proved = plan.planReconnections(mesh.router, {&net}, {&driver}, true);
    if (dense_reverse)
        require(outputReconnectionWork() - before < full_search_states_per_hop,
                "rejoining three branches spent more than a hop allowance in the reverse lanes");
    require(proved, "the isolated sink must connect after the larger branch");
    require(plan.retained.size() == 3, "all three sinks must retain their terminal paths");
    plan.install();
    const auto &leaf = mesh.route(first);
    const bool correct_leaf = separate_exit
        ? leaf.front().type != Wire::WIRE_FORK && leaf.front().from == placed
        : leaf.front().type == Wire::WIRE_FORK && leaf.front().to == shared;
    require(correct_leaf && mesh.route(second).front().from == placed,
            "wrong owner after splitting the old fork");
    const auto &retained = mesh.route(third);
    require(retained.size() == child.size() + 1 && retained.front().type == Wire::WIRE_FORK &&
            retained.front().to == shared && retained[1].jump == child.front().jump,
            "the third sink must retain its private path without a copy of the new trunk");
    for (const auto &task : {first, second, third})
        require(mesh.router.routeTaskIsComplete(task), "disconnected sink after joining the retained tree");
    mesh.audit();
}

// Reuse the restored output's first JUMP when it is the only Takeoff to the pending load.
// Called by case8182() for a direct Landing and one with a private downstream JUMP.
static void checkPlacementThroughRestoredTrunk(bool direct)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(12, 10);
    constexpr Coord old{1, 4}, fork{4, 4}, left{4, 6}, right{6, 4};
    constexpr Coord placed{7, 2}, relay{7, 4};
    const Coord sink = direct ? relay : Coord{9, 4};
    auto &driver = mesh.cell(old, "driver", {{"O", true}});
    auto &a = mesh.cell(left, "left", {{"I0", false}}, true);
    auto &b = mesh.cell(right, "right", {{"I0", false}}, true);
    auto &load = mesh.cell(sink, "load", {{"I0", false}}, true);
    auto &net = mesh.net(driver, "O", a, "I0", "tree");
    mesh.net(driver, "O", b, "I0", "tree");
    mesh.net(driver, "O", load, "I0", "tree");
    auto first = mesh.task(net, driver, a);
    auto second = mesh.task(net, driver, b);
    auto trigger = mesh.task(net, driver, load);
    mesh.packable(placed);
    const auto original = mesh.line({old, fork, left});
    Route tail{mesh.jump(fork, right, anchor_node)};
    tail.front().pos = ROUTE_POS_FORK;
    tail.front().owns_dst = false;
    mesh.ground(tail, right, anchor_node);
    const auto shared = mesh.jump(placed, relay, output_local, anchor_node, 0, true);
    mesh.jump(relay, fork, anchor_node);
    if (!direct)
        mesh.jump(relay, sink, anchor_node);
    mesh.arc(sink, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, input_local);
    mesh.finalize();
    mesh.store(first, original);
    mesh.store(second, tail);
    b.wires.front().insert(b.wires.front().begin(), forkAfter(original[1]));
    mesh.audit();

    std::string reason;
    const bool routed = mesh.router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(routed, "the restored Takeoff must remain available to its driver: " + reason);
    const auto &branch = mesh.route(trigger);
    require(driver.coord == placed && branch.size() >= 3 && branch.front().type == Wire::WIRE_FORK &&
            forkMatches(branch.front(), shared) && !branch[1].owns_dst,
            "the new branch must use the arrival owned by the restored trunk");
    require(mesh.router.routeTaskIsComplete(first) && mesh.router.routeTaskIsComplete(second) &&
            mesh.router.routeTaskIsComplete(trigger), "the moved tree lost a load");
    mesh.audit();
}

// Verify that short and winding approaches preserve each fork through both driver moves.
// Called by the routing regression dispatcher.
// Each case owns a fresh fabric, placement and set of physical leases.
void case8182()
{
    checkMovedFork(true, false, true, false, ForkApproach::outside_corridor);
    checkMovedFork(true, false, false, false, ForkApproach::repeated_fork);
    checkPlacementThroughRestoredTrunk(false);
    checkPlacementThroughRestoredTrunk(true);
    checkSplitForkOrder(false);
    checkSplitForkOrder(true);
    checkSplitForkOrder(true, true);
    checkMovedFork(true, false, false, true, ForkApproach::typed_relay);
    checkMovedFork(true, false, false, true, ForkApproach::dense_direct);
    checkMovedFork(true, false, false, true, ForkApproach::distant_fork);
    checkMovedFork(true, false, false, true, ForkApproach::winding_fork);
    checkMovedFork(true, false, true, false, ForkApproach::dense_direct);
    checkMovedFork(true, false, true, false, ForkApproach::dense_two_jumps);
    for (bool backward : {false, true})
    {
        checkMovedFork(backward, false, true);
        checkMovedFork(backward, false, false);
        checkMovedFork(backward, true, false);
        checkMovedFork(backward, true, false, true);
    }
}
}
