#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

static void checkRemoteRetainedGrounding(bool wide, bool nested = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 16);
    constexpr Coord driver{9, 15}, remote_branch{8, 14}, sink{7, 0}, sibling{9, 1};
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "routed_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto retained = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, remote_branch, {9, 8}, {9, 4}, sibling});
    const auto expected = wide ? mesh.line({driver, remote_branch, {1, 14}, {0, 8}, {0, 2}, sink})
                               : mesh.line({driver, remote_branch, {4, 14}, {4, 8}, {4, 2}, sink});
    if (!wide)
    {
        constexpr int unreachable_dst = 90, entry_joint = 220, relay_joint = 230;
        mesh.jump({7, 1}, sink, 190, unreachable_dst, 6, true);
        mesh.arc(sink, CB_NODE_DST, unreachable_dst, CB_NODE_JOINT, entry_joint);
        mesh.arc(sink, CB_NODE_JOINT, entry_joint, CB_NODE_JOINT, relay_joint);
        for (int joint = 240; joint < 1000; ++joint)
        {
            mesh.arc(sink, CB_NODE_JOINT, relay_joint, CB_NODE_JOINT, joint);
            mesh.arc(sink, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);
        }
    }
    mesh.finalize();
    mesh.store(retained, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_preemption_enabled = router.fanout_preemption_enabled = nested;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    std::optional<pnr::RouteDesign::ActiveRouteRequest> enclosing;
    if (nested)
        enclosing.emplace(router, retained, true);
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    const bool complete = traceMovingConnection(router, request, true,
                                                MovingForwardProbe::before_endpoint_relocation);
    require(active.finish(complete), "the placed Fanout missed its free remote Grounding");
    const auto retry = wide ? "wider_retry=true " : "wider_retry=false ";
    const std::string spent = "states_used=" + std::to_string(full_search_states_per_hop) + ' ';
    require(std::ranges::any_of(router.failure_decisions, [&](const auto &event)
    {
        return event.contains("phase=nearby_retained_grounding ") &&
               event.contains(retry) && event.contains("success=false") && (wide || event.contains(spent));
    }), "the nearby retained search did not finish with the expected bounds and work");
    // Check the nearby probe reached the wider corridor or spent its work inside the ordinary bounds.
    // Called by any_of() for the recorded Grounding decisions.
    require(std::ranges::any_of(router.failure_decisions, [&](const auto &event)
    {
        return event.contains("phase=remote_retained_grounding ") &&
               event.contains(retry) && event.contains("success=true");
    }), "the placed probe missed the free route from the remote retained branch");
    // Check that the remote search used the required corridor and reached the retained DST.
    // Called by any_of() for the recorded Grounding decisions.
    require(std::ranges::none_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_BEGIN phase=retained_tree ");
    }), nested ? "the nested Fanout traced the retained tree before remote Grounding"
               : "the placed probe traced the retained tree before remote Grounding");
    // Detect a deep Forward trace entered before the short reverse proof.
    // Called by none_of() for the recorded Moving decisions.
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(retained), trunk);
    require(request.from->coord == driver && request.to->coord == sink,
            "the placed probe changed a Fanout endpoint");
    require(router.route_stats.preempt_success == 0, "the free suffix displaced another route");
    if (enclosing)
        require(enclosing->finish(true), "the enclosing route did not complete");
    mesh.audit();
}
// Check the free Grounding path to the remote retained DST after the nearby probe fails.
// Called by case780() for ordinary and wider probes and for a nested Fanout.

void case780()
{
    checkRemoteRetainedGrounding(true);
    checkRemoteRetainedGrounding(false);
    checkRemoteRetainedGrounding(false, true);
}
// Exercise early remote Grounding after a wider retry and after nearby state exhaustion.
// Called by runRoutingEngineRegression() for 7.80_moving_checks_wider_remote_retained_grounding.

} // namespace routing_engines
