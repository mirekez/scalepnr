#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case820()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, first{3, 4}, second{3, 6}, relay{5, 4};
    constexpr Coord old_sink{8, 4}, new_sink{8, 5};
    auto &driver = mesh.cell(source, "driver", {{"O", true}}, true);
    auto &sink = mesh.cell(old_sink, "receiver", {{"I0", false}}, true);
    mesh.packable(first);
    mesh.packable(second);
    mesh.packable(new_sink);
    auto &net = mesh.net(driver, "O", sink, "I0", "needs_grounding");
    auto task = mesh.task(net, driver, sink);
    mesh.line({first, relay, old_sink});
    mesh.line({second, relay, old_sink});
    const auto expected = mesh.line({source, {5, 5}, new_sink});

    constexpr Coord victim_source{1, 1}, victim_sink{8, 1};
    auto &transit_source = mesh.cell(victim_source, "transit_source", {{"O", true}});
    auto &transit_sink = mesh.cell(victim_sink, "transit_sink", {{"I0", false}});
    auto &owner = mesh.net(transit_source, "O", transit_sink, "I0", "grounding_owner");
    const auto victim = mesh.task(owner, transit_source, transit_sink);
    Route owned{mesh.pin(victim_source, output_local, true),
                mesh.jump(victim_source, relay, output_local, 71, 7, true),
                mesh.jump(relay, old_sink, 71, landing_node, 9),
                mesh.jump(old_sink, victim_sink, landing_node, 72, 7)};
    mesh.ground(owned, victim_sink, 72);
    mesh.finalize();
    mesh.store(victim, owned);

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    std::string reason;
    const bool complete = router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(complete, reason);
    require(std::ranges::count_if(router.failure_decisions, [](const std::string &decision)
    {
        return decision.contains("TRUNK_LEASE_REJECT phase=replacement_proof") &&
               decision.contains("occupied_grounding=true");
    }) == 1, "Moving retried the occupied Grounding through another driver placement");
    // Count the rejected proofs for the occupied Grounding before the sink moves.
    // Called by count_if() for each recorded routing decision.
    require(router.routeTaskIsComplete(task) && driver.coord == source && sink.coord == new_sink,
            "the alternate sink placement did not complete the trunk from the original driver");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(victim), owned);
    require(router.pending_route_todo.empty(), "a rejected Grounding queued its owner");
    mesh.audit();
}
// Try a different sink Grounding after the selected driver's replacement proof fails.
// Called by runRoutingEngineRegression() for 8.20_moving_trunks_try_new_grounding_after_rejected_driver_move.

} // namespace routing_engines
