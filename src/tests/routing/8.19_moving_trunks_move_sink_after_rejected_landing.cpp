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

void case819()
{
    checkRejectedLanding();
    checkNearbySinkBeforeDeepDriverSearch();
}
// Check the two reasons Moving Trunks can use a nearby sink.
// Called by runRoutingEngineRegression() for 8.19_moving_trunks_move_sink_after_rejected_landing.

} // namespace routing_engines
