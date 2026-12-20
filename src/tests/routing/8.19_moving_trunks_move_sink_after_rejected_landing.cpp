#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

static void checkRejectedLanding()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{1, 4}, relay{5, 4}, old_sink{8, 4}, next_sink{8, 5};
    auto &driver = mesh.cell(source, "held_driver", {{"O", true}});
    auto &sink = mesh.cell(old_sink, "receiver", {{"I0", false}}, true);
    driver.outline.fixed = true;
    mesh.packable(next_sink);
    auto &net = mesh.net(driver, "O", sink, "I0", "needs_landing");
    auto task = mesh.task(net, driver, sink);
    mesh.line({source, relay, old_sink});
    const auto expected = mesh.line({source, {5, 5}, next_sink});

    const Coord victim_source{1, 1}, victim_sink{8, 1};
    auto &transit_source = mesh.cell(victim_source, "transit_source", {{"O", true}});
    auto &transit_sink = mesh.cell(victim_sink, "transit_sink", {{"I0", false}});
    auto &owner = mesh.net(transit_source, "O", transit_sink, "I0", "landing_owner");
    const auto victim = mesh.task(owner, transit_source, transit_sink);
    Route owned{mesh.pin(victim_source, output_local, true),
                mesh.jump(victim_source, relay, output_local, 71, 7, true),
                mesh.jump(relay, old_sink, 71, anchor_node, 9),
                mesh.jump(old_sink, victim_sink, anchor_node, 72, 7)};
    mesh.ground(owned, victim_sink, 72);
    mesh.finalize();
    mesh.store(victim, owned);

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    std::string reason;
    require(!router.routeWithDriverMoving(task, nullptr, &reason, nullptr, nullptr, nullptr, nullptr,
                                          /*fixed_endpoints=*/true),
            "the occupied Landing unexpectedly allowed a fixed route");
    expectPath(mesh.route(victim), owned);
    require(std::ranges::any_of(router.failure_decisions, [](const std::string &decision)
            { return decision.contains("TRUNK_LEASE_REJECT phase=replacement_proof") &&
                     decision.contains("occupied_landing=true"); }),
            "the fixture did not exercise a rejected replacement for occupied Landing");
    reason.clear();
    require(router.moveUnfinishedTrunk(task, nullptr, &reason), reason);
    require(router.routeTaskIsComplete(task) && driver.coord == source && sink.coord == next_sink,
            "the placed driver did not reach the alternate Landing after moving the sink");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(victim), owned);
    require(router.pending_route_todo.empty(), "a rejected Landing queued its owner");
    mesh.audit();
}
// Move a trunk sink past a rejected replacement proof at the placed driver's first Landing.
// Called by case819().

static void checkNearbySinkBeforeDeepDriverSearch()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord source{1, 1}, old_sink{8, 8}, next_sink{8, 9}, unconnected_sink{9, 8};
    constexpr int lane_base = 80, lanes = 12;
    auto &driver = mesh.cell(source, "driver", {{"O", true}}, true);
    auto &sink = mesh.cell(old_sink, "sink", {{"I0", false}}, true);
    driver.outline.fixed = true;
    mesh.packable(next_sink);
    auto &net = mesh.net(driver, "O", sink, "I0", "nearby_sink");
    auto task = mesh.task(net, driver, sink);
    const auto expected = mesh.line({source, {2, 2}, {3, 3}, {4, 4}, {5, 5},
                                     {6, 6}, {7, 7}, {7, 8}, next_sink});
    mesh.packable(unconnected_sink);
    const auto unconnected = mesh.jump({9, 7}, unconnected_sink, lane_base, anchor_node);
    mesh.arc(unconnected_sink, CB_NODE_DST, unconnected.dst, CB_NODE_LOCAL, input_local);

    const auto final_jump = mesh.jump({8, 7}, old_sink, lane_base, anchor_node);
    mesh.arc(old_sink, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, input_local);
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.arc({8, 7}, CB_NODE_DST, lane_base + lane, CB_NODE_SRC, final_jump.jump);
        for (int y = 1; y < 7; ++y)
        {
            const auto edge = mesh.jump({8, y}, {8, y + 1}, lane_base, lane_base + lane, lane);
            for (int predecessor = 1; predecessor < lanes; ++predecessor)
                mesh.arc({8, y}, CB_NODE_DST, lane_base + predecessor, CB_NODE_SRC, edge.jump);
        }
    }
    mesh.finalize();

    const auto before = work(Engine::moving_trunk);
    const auto before_forward = work(Engine::moving_destination);
    std::string reason;
    require(mesh.router.moveUnfinishedTrunk(task, nullptr, &reason), reason);
    const auto states = work(Engine::moving_trunk) - before;
    require(driver.coord == source && sink.coord == next_sink, "Moving did not use the reachable sink");
    require(states < 2 * initial_moving_placement_states,
            "Moving used its deep driver scan before trying the nearby sink: " + std::to_string(states));
    require(work(Engine::moving_destination) > before_forward, "Moving skipped the forward trace from the fixed driver");
    expectPath(mesh.route(task), expected);
    require(mesh.router.pending_route_todo.empty(), "Moving left unfinished routing");
    mesh.audit();
}
// Prove the reachable nearby sink before expending the deep driver search.
// Called by case819() with a dense reverse component and an unconnected sink candidate.

static void checkSinkInputTransit(bool free_alternative, bool move_other = false)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, old_sink{8, 4}, next_sink{5, 4}, other_source{3, 2};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &other = mesh.cell(other_source, "other_driver", {{"O", true}}, move_other);
    auto &sink = mesh.cell(old_sink, "receiver", {{"I0", false}, {"I1", false}}, true);
    driver.outline.fixed = true;
    other.outline.fixed = !move_other;
    mesh.packable(next_sink);
    auto &signal = mesh.net(driver, "O", sink, "I0", "trigger");
    auto &control = mesh.net(other, "O", sink, "I1", "control");
    auto task = mesh.task(signal, driver, sink);
    auto input = mesh.task(control, other, sink, "I1");
    auto trigger = mesh.line({source, next_sink});
    // The first incoming DST is used by a route with no bypass.
    constexpr Coord busy_source{3, 1}, busy_relay{4, 2}, busy_sink{6, 1};
    auto &unrelated = mesh.cell(busy_source, "unrelated", {{"O", true}});
    auto &load = mesh.cell(busy_sink, "load", {{"I0", false}});
    auto &net = mesh.net(unrelated, "O", load, "I0", "no_bypass");
    const auto occupied = mesh.task(net, unrelated, load);
    Route blocked{mesh.pin(busy_source, output_local, true),
                  mesh.jump(busy_source, busy_relay, output_local, 70, 1, true),
                  mesh.jump(busy_relay, next_sink, 70, 41, 1),
                  mesh.jump(next_sink, busy_sink, 41, 72, 1)};
    mesh.ground(blocked, busy_sink, 72);
    mesh.arc(next_sink, CB_NODE_DST, 41, CB_NODE_LOCAL, secondary_local);

    auto jump = mesh.jump(other_source, next_sink, output_local, 42, 0, true);
    Route expected{mesh.pin(other_source, output_local, true), jump};
    mesh.ground(expected, next_sink, 42, secondary_local);
    const auto transit = occupyJump(mesh, jump);
    constexpr Coord free_sink{6, 5};
    const Coord other_site = move_other ? Coord{7, 6} : other_source;
    if (move_other)
        mesh.packable(other_site);
    if (free_alternative)
    {
        mesh.packable(free_sink);
        trigger = mesh.line({source, {4, 5}, free_sink});
        expected = {mesh.pin(other_site, output_local, true),
                    mesh.jump(other_site, free_sink, output_local, 43, 1, true)};
        mesh.ground(expected, free_sink, 43, secondary_local);
    }
    mesh.finalize();
    mesh.store(occupied, blocked);
    mesh.router.moving_stage = mesh.router.moving_trunks_stage = true;
    mesh.router.route_progress_stage = pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
    mesh.router.route_preemption_enabled = true;
    std::string reason;
    const bool completed = mesh.router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(completed, "could not move the two-input sink: " + reason);
    require(sink.coord == (free_alternative ? free_sink : next_sink),
            "Moving must prefer a free second input and still try transit when required");
    require(other.coord == other_site, "the second pass skipped the site with a free Landing");
    expectPath(mesh.route(task), trigger);
    expectPath(mesh.route(input), expected);
    expectPath(mesh.route(occupied), blocked);
    expectPath(mesh.route(transit.task), free_alternative ? transit.original : transit.bypass);
    require(mesh.router.pending_route_todo.empty(), "sink input preemption left unfinished work");
    mesh.audit();
}
// Check that a second input can use a DST whose transit route has a proved replacement.
// Called by case819() to check the sink placement preview and final allocation together.

static void checkRejectedSinkRollback(bool earlier_cut)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, old_sink{8, 4}, candidate{5, 4}, other_source{3, 2};
    auto &driver = mesh.cell(source, "trigger_driver", {{"O", true}});
    auto &other = mesh.cell(other_source, "other_driver", {{"O", true}});
    auto &sink = mesh.cell(old_sink, "receiver", {{"I0", false}, {"I1", false}}, true);
    driver.outline.fixed = other.outline.fixed = true;
    mesh.packable(candidate);
    auto &signal = mesh.net(driver, "O", sink, "I0", "trigger");
    auto &control = mesh.net(other, "O", sink, "I1", "control");
    auto task = mesh.task(signal, driver, sink);
    auto input = mesh.task(control, other, sink, "I1");
    mesh.line({source, candidate});
    mesh.jump({5, 6}, candidate, output_local, 42, 0, true);
    mesh.arc(candidate, CB_NODE_DST, 42, CB_NODE_LOCAL, secondary_local);
    Route original{mesh.pin(other_source, output_local, true),
                   mesh.jump(other_source, old_sink, output_local, 43, 1, true)};
    mesh.ground(original, old_sink, 43, secondary_local);
    const auto prior = connection(mesh, {2, 7}, {6, 7});
    const auto prior_path = mesh.line({{2, 7}, {6, 7}});
    mesh.finalize();
    const auto prior_index = mesh.store(prior, prior_path);
    mesh.store(input, original);
    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest outer(router, task, true);
    if (earlier_cut)
        router.rememberCutRoute(*prior.net, prior_index);
    std::string reason;
    require(!router.moveUnfinishedTrunk(task, nullptr, &reason), "a disconnected input was accepted");
    require(sink.coord == old_sink, "failed relocation did not restore the sink");
    expectPath(mesh.route(input), original);
    require(!router.routeWasCut(input), "the enclosing request still lists the restored input as displaced");
    require(router.hasCutRoutes() == earlier_cut && router.routeWasCut(prior) == earlier_cut,
            "rollback changed the enclosing request's previous cuts");
    mesh.audit();
}
// Reject a reachable trial site when its second input cannot reconnect, then check the outer request.
// Called by case819() to verify placement, route and displacement rollback together.

void case819()
{
    checkRejectedSinkRollback(false);
    checkRejectedSinkRollback(true);
    checkRejectedLanding();
    checkNearbySinkBeforeDeepDriverSearch();
    checkSinkInputTransit(false);
    checkSinkInputTransit(true);
    checkSinkInputTransit(true, true);
}
// Check nearby sink placement and preemption of transit routes for its inputs.
// Called by runRoutingEngineRegression() for 8.19_moving_trunks_move_sink_after_rejected_landing.

} // namespace routing_engines
