#include "Mesh.h"

#include <algorithm>
#include <format>

namespace routing_engines
{

static void checkNearbyDriverBeforeDeepRetainedTrace(bool protected_placements)
{
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord driver{8, 5}, sink{8, 4}, sibling_at{9, 8};
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &sibling = mesh.cell(sibling_at, "stable_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", sibling, "I0", "request");
    const auto retained = mesh.task(*request.net, *request.from, sibling);
    const auto trunk = mesh.line({driver, {8, 7}, sibling_at});
    const auto expected = mesh.line({driver, {7, 6}, {1, 6}, {1, 4}, {7, 4}, sink});
    mesh.finalize();
    mesh.store(retained, trunk);
    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_preemption_enabled = router.fanout_preemption_enabled = protected_placements;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    std::optional<pnr::RouteDesign::ActiveRouteRequest> enclosing;
    if (protected_placements)
    {
        router.moving_trunks_stage = true;
        router.moving_input_cells.insert(request.from);
        router.moving_input_cells.insert(request.to);
        enclosing.emplace(router, retained, true);
    }

    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    const auto probe = protected_placements ? MovingForwardProbe::protected_endpoint
                                            : MovingForwardProbe::before_endpoint_relocation;
    const bool connected = router.routeFanoutTask(request, 0, probe);
    require(connected, "the nearby mapped driver missed the free wider Takeoff");
    require(active.finish(connected), "the in-place Fanout left work unfinished");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(retained), trunk);
    require(request.to->coord == sink && router.route_stats.preempt_success == 0,
            "the free wider path needed a lease cut or a different sink");
    const auto widened_takeoff = [](const auto &event)
    {
        const bool wider_backward = event.contains("phase=source_backward ") &&
                                    event.contains("wider_retry=true");
        const bool wider_arrival = event.contains("phase=source_wider_arrivals ") &&
                                   event.contains("wider_suffix=true");
        return (wider_backward || wider_arrival) && event.contains("success=true");
    };
    // Identify a placed Takeoff completed by a wider Backward trace or arrival proof.
    // Called by any_of() over the Fanout's search decisions.
    require(std::ranges::any_of(router.failure_decisions, widened_takeoff),
            "the placed Takeoff did not complete a wider proof after the narrow route failed");
    const auto started_retained_tree = [](const auto &event)
    {
        return event.contains("CONNECTION_BEGIN phase=retained_tree ");
    };
    // Detect the deep retained scan that would delay the nearby driver proof.
    // Called by none_of() over the Fanout's search decisions.
    require(std::ranges::none_of(router.failure_decisions, started_retained_tree),
            "a deep retained trace ran before the nearby driver's reserved proof");
    if (enclosing)
        require(enclosing->finish(true), "the enclosing move left work unfinished");
    require(router.pending_route_todo.empty(), "the free Fanout was deferred");
    mesh.audit();
}
// Reconnect a nearby Fanout by the free wider Takeoff after retained Grounding fails.
// Called by case787() for a placed Fanout before relocation and for a protected nested input.

void case787()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(28, 20);
    constexpr Coord driver{17, 6}, old_sink{11, 10}, new_sink{16, 9};
    constexpr Coord first_branch{16, 6}, sibling_at{14, 6};
    constexpr Coord branch_approach{13, 7}, driver_approach{12, 9};
    auto request = connection(mesh, driver, old_sink);
    request.fanout = true;
    request.from->outline.fixed = true;
    auto &sibling = mesh.cell(sibling_at, "sibling", {{"I0", false}});
    mesh.net(*request.from, "O", sibling, "I0", "request");
    const auto retained = mesh.task(*request.net, *request.from, sibling);
    const auto trunk = mesh.line({driver, first_branch, sibling_at});
    mesh.packable(new_sink);
    Route replacement{trunk[0], trunk[1], mesh.jump(first_branch, new_sink, landing_node)};
    mesh.ground(replacement, new_sink, landing_node);

    for (int lane = 0; lane < 7; ++lane)
    {
        mesh.jump(sibling_at, branch_approach, landing_node, 80 + lane, lane);
        mesh.jump(driver, driver_approach, output_local, 90 + lane, lane + 2, true);
        mesh.jump(branch_approach, {12, 8}, 80 + lane, 97);
        mesh.jump(driver_approach, {10, 9}, 90 + lane, 98);
    }
    mesh.arc({12, 8}, CB_NODE_DST, 97, CB_NODE_LOCAL, 190);
    mesh.arc({10, 9}, CB_NODE_DST, 98, CB_NODE_LOCAL, 190);

    constexpr int unrelated_entry = 66;
    mesh.jump({9, 9}, old_sink, background_output, unrelated_entry, 0, true);
    mesh.arc(old_sink, CB_NODE_DST, unrelated_entry, CB_NODE_JOINT, 220);
    mesh.arc(old_sink, CB_NODE_JOINT, 220, CB_NODE_JOINT, 230);
    for (int joint = 240; joint < 2700; ++joint)
    {
        mesh.arc(old_sink, CB_NODE_JOINT, 230, CB_NODE_JOINT, joint);
        mesh.arc(old_sink, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);
    }
    mesh.finalize();
    mesh.store(retained, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_preemption_enabled = false;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    const auto before = work(Engine::backward_join);
    require(!router.routeFanoutTask(request, 0, MovingForwardProbe::before_endpoint_relocation),
            "the unrelated component reached the placed sink");
    const auto expanded = work(Engine::backward_join) - before;
    require(request.to->coord == old_sink, "the placed probe moved the sink");
    for (const auto *phase : {"phase=retained_tree", "phase=source_exit"})
        require(std::ranges::any_of(router.failure_decisions, [&](const auto &event)
        {
            return event.contains("CONNECTION_BEGIN") && event.contains(phase);
        }), std::format("the placed probe skipped {}", phase));
    require(expanded > 0 && expanded <= ROUTE_DIRECTION_SWITCH_DISTANCE * full_search_states_per_hop,
            std::format("the placed Fanout used {} Grounding states", expanded));

    router.route_preemption_enabled = true;
    std::string reason;
    require(router.routeWithSinkMoving(request, nullptr, &reason, false), reason);
    require(request.to->coord == new_sink && router.routeTaskIsComplete(request),
            "Moving destinations did not connect the alternate sink");
    expectPath(mesh.route(request), replacement);
    expectPath(mesh.route(retained), trunk);
    require(router.pending_route_todo.empty(), "the sink move left unfinished connections");
    mesh.audit();
    checkNearbyDriverBeforeDeepRetainedTrace(false);
    checkNearbyDriverBeforeDeepRetainedTrace(true);
}
// Bound the placed Fanout search and check its nearby driver before moving the sink.
// Called by runRoutingEngineRegression() for 7.87_moving_shares_placed_fanout_grounding.

} // namespace routing_engines
