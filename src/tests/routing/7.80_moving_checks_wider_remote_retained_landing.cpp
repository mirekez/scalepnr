#include "Mesh.h"
#include "TraceRouteBackward.h"

#include <algorithm>

namespace routing_engines
{

// Check the free Landing path to the remote retained DST after the nearby probe fails.
// Called by case780() for ordinary and wider probes and for a nested Fanout.
static void checkRemoteRetainedLanding(bool wide, bool nested = false, bool exhaust_component = false)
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
    Route expected;
    if (exhaust_component)
    {
        expected = {trunk[0], trunk[1], mesh.jump(remote_branch, {4, 14}, anchor_node),
            mesh.jump({4, 14}, {4, 8}, anchor_node),
            mesh.jump({4, 8}, {4, 2}, anchor_node), mesh.jump({4, 2}, sink, anchor_node)};
        mesh.ground(expected, sink, anchor_node, input_local, 215);
        for (int dst = 400; dst < 2500; ++dst)
            mesh.arc(sink, CB_NODE_DST, dst, CB_NODE_LOCAL, input_local);
    }

    else if (wide)
        expected = mesh.line({driver, remote_branch, {1, 14}, {0, 8}, {0, 2}, sink});
    else
        expected = mesh.line({driver, remote_branch, {4, 14}, {4, 8}, {4, 2}, sink});
    if (!wide)
    {
        constexpr int unreachable_dst = 90, entry_joint = 220, relay_joint = 230;
        mesh.jump({7, 1}, sink, 190, unreachable_dst, 6, true);
        mesh.arc(sink, CB_NODE_DST, unreachable_dst, CB_NODE_JOINT, entry_joint);
        mesh.arc(sink, CB_NODE_JOINT, entry_joint, CB_NODE_JOINT, relay_joint);
        constexpr int first_joint = 240;
        constexpr int end_joint = first_joint + full_search_states_per_hop;
        for (int joint = first_joint; joint < end_joint; ++joint)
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
    const bool complete = visitMovingConnection(router, request, true,
                                                MovingForwardProbe::before_endpoint_relocation);
    require(active.finish(complete), "the placed Fanout missed its free remote Landing");
    const auto retry = wide ? "wider_retry=true " : "wider_retry=false ";
    const std::string spent = "states_used=" + std::to_string(full_search_states_per_hop) + ' ';
    // Check the nearby probe reached the wider corridor or spent its work inside the ordinary bounds.
    // Called by any_of() for the recorded Landing decisions.
    require(std::ranges::any_of(router.failure_decisions, [&](const auto &event)
    {
        return event.contains("phase=nearby_retained_landing ") &&
               event.contains(retry) && event.contains("success=false") && (wide || event.contains(spent));
    }), "the nearby retained search did not finish with the expected bounds and work");
    // Check that the remote search used the required corridor and reached the retained DST.
    // Called by any_of() for the recorded Landing decisions.
    require(std::ranges::any_of(router.failure_decisions, [&](const auto &event)
    {
        return event.contains("phase=remote_retained_landing ") &&
               event.contains(retry) && event.contains("success=true");
    }), "the placed probe missed the free route from the remote retained branch");
    require(std::ranges::none_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_BEGIN phase=retained_tree ");
    }), nested ? "the nested Fanout traced the retained tree before remote Landing"
               : "the placed probe traced the retained tree before remote Landing");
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

// Check that a long Landing JUMP directs the remaining search toward a reachable retained DST.
// Called by case780() after the placed and nested Fanout probes.
// Each decoy JUMP has a separate live anchor the old heading can try first.
static void checkRetainedHeadingAfterLongJump()
{
    using namespace fpga;
    Mesh mesh(10, 10);
    constexpr Coord driver{4, 9}, nearby{2, 2}, remote{8, 7};
    constexpr Coord sink{1, 1}, departure{8, 1}, sibling{9, 9};
    auto request = connection(mesh, driver, sink);
    auto &other = mesh.cell(sibling, "retained_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto retained = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, nearby, remote, sibling});
    Route expected{mesh.jump(remote, departure, anchor_node),
                   mesh.jump(departure, sink, anchor_node)};
    mesh.ground(expected, sink, anchor_node);
    for (int lane = 0; lane < 12; ++lane)
    {
        const int anchor = 60 + lane;
        mesh.jump({7, 2}, departure, 190, anchor, lane, true);
        mesh.arc(departure, CB_NODE_DST, anchor, CB_NODE_SRC, expected[1].jump);
    }

    mesh.finalize();
    mesh.store(retained, trunk);
    NodeMask input;
    input.setBit(input_local);
    const pnr::RouteAnchorOffsets anchors{{{&mesh.tile(nearby), anchor_node}, 0},
                                         {{&mesh.tile(remote), anchor_node}, 1}};
    auto index = mesh.router.backwardResolveIndex(sink, 10);
    const pnr::RouteEndpoints endpoints;
    pnr::TraceRouteBackward trace;
    trace.docking = &endpoints;
    trace.retained_anchors = &anchors;
    trace.max_expansions = 10;
    size_t work_left = trace.max_expansions;
    trace.moving_work_left = &work_left;
    const auto result = trace.visitBackward(mesh.tile(sink), input, nearby, index, nullptr,
                                  nullptr, {}, nullptr, 2);
    require(result.success && result.completed_from_anchor && result.anchor_id == 1,
            "the backward trace kept aiming at a retained DST outside the corridor");
    expectPath(result.fragments, expected);
    expectPath(mesh.route(retained), trunk);
    mesh.audit();
}

// Exercise early remote Landing after a wider retry and after nearby state exhaustion.
// Called by runRoutingEngineRegression() for 7.80_moving_checks_wider_remote_retained_landing.
void case780()
{
    checkRemoteRetainedLanding(true);
    checkRemoteRetainedLanding(false);
    checkRemoteRetainedLanding(false, true);
    checkRemoteRetainedLanding(false, false, true);
    checkRetainedHeadingAfterLongJump();
}

} // namespace routing_engines
