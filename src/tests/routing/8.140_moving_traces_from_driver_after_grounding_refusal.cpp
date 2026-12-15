#include "Mesh.h"
#include "MovingLimits.h"

#include <algorithm>

namespace routing_engines
{

void case8140()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{1, 4}, relay{5, 4}, old_sink{8, 4}, next_sink{2, 6}, alternate_driver{6, 6}, alternate_sink{8, 5};
    auto &driver = mesh.cell(source, "driver", {{"O", true}}, true);
    auto &sink = mesh.cell(old_sink, "receiver", {{"I0", false}}, true);
    sink.pnr_completed = true;
    mesh.packable(alternate_driver);
    mesh.packable(alternate_sink);
    mesh.line({alternate_driver, alternate_sink});
    mesh.packable(next_sink);
    auto &net = mesh.net(driver, "O", sink, "I0", "needs_grounding");
    auto task = mesh.task(net, driver, sink);
    mesh.line({source, relay, old_sink});
    const auto expected = mesh.line({source, next_sink});

    const Coord victim_source{1, 1}, victim_sink{8, 1};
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
    startMovingStageTimers(router);
    router.route_preemption_enabled = true;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
    std::string reason;
    const bool complete = router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(complete, reason);
    require(std::ranges::any_of(router.failure_decisions, [](const std::string &decision)
            { return decision.contains("TRUNK_LEASE_REJECT phase=replacement_proof") &&
                     decision.contains("occupied_grounding=true"); }),
            "the fixture did not exercise a rejected replacement for occupied Grounding");
    require(router.routeTaskIsComplete(task) && driver.coord == source && sink.coord == next_sink,
            "the placed driver did not reach the alternate Grounding after moving the sink");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(victim), owned);
    require(router.pending_route_todo.empty(), "a rejected Grounding queued its owner");
    mesh.audit();
}
// Keep the original driver when only its sink needs to move after a refused Grounding.
// Called by runRoutingEngineRegression() for 8.140_moving_traces_from_driver_after_grounding_refusal.
} // namespace routing_engines
