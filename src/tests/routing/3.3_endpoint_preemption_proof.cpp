#include "Mesh.h"

#include <array>

namespace routing_engines
{

namespace
{

// Check that bounded Landing proves the full path before the occupied Takeoff is cut.
// Used by case33() for the in-range route.
void checkBoundedEndpointProof()
{
    Mesh m;
    const Coord source{3, 3}, sink{7, 3};
    auto task = connection(m, source, sink);
    const auto proposed = m.line({source, {4, 3}, {6, 3}, sink});
    const auto victim = occupyJump(m, proposed[1]);
    m.finalize();
    auto index = m.router.backwardResolveIndex(sink, 5);
    const auto proof = pnr::visitLanding({m.tile(sink), NodeMask{0, 1} << input_local},
        pnr::LandingAnchor{.tile = m.tile(source), .node = output_local, .source_local = true},
        {.radius = 5, .index = &index, .allow_takeoff_preemption = true});
    require(!proof.success && !proof.blocked_bridges.empty(),
            "RouteEndpoints did not prove the occupied first jump");
    pnr::ReverseJoinResult exact;
    require(pnr::materializeBlockedTakeoff(proof.blocked_bridges.front(), exact),
            "occupied first jump lacks a complete proof");
    expectPath(exact.fragments, proposed);
    expectPath(m.route(victim.task), victim.original);

    m.router.route_preemption_enabled = true;
    require(m.router.routeNetTask(task), "normal routing rejected RouteEndpoints's valid proof");
    expectPath(m.route(task), proposed);
    expectPath(m.route(victim.task), victim.bypass);
    require(m.router.route_stats.preempt_success == 1, "proof did not drive an eligible cut");
    m.audit();
}

// Reject a candidate before cutting when its requester is routable and the victim has no replacement.
// Called by case33().
static void checkUnprovedVictimPreservesBothRoutes()
{
    Mesh mesh;
    const Coord source{3, 3}, sink{7, 3};
    auto task = connection(mesh, source, sink);
    const auto proposed = mesh.line({source, {4, 3}, {6, 3}, sink});
    const auto victim = occupyJump(mesh, proposed[1]);
    const auto &bypass = victim.bypass[3];
    mesh.tile(bypass.from).cb_type->dst_src[bypass.local].nodes.clearBit(bypass.jump);
    mesh.finalize();
    mesh.router.route_preemption_enabled = true;
    Route candidate;
    require(!fixedTrace(mesh, task, source, output_local, candidate, false, true) &&
                candidate.empty() && mesh.router.route_stats.preempt_success == 0,
            "the requester took an occupied JUMP without a replacement for its owner");
    expectPath(mesh.route(victim.task), victim.original);
    require(fpga::isRouteComplete(mesh.route(victim.task)) &&
                mesh.router.pending_route_todo.empty(),
            "failed proof damaged the victim or parked its routing work");
    mesh.audit();
}

// Prove the incumbent's short bypass before exploring the angle-ranked dead corridor.
// Called by case33() with a short bypass, a nine-JUMP bypass and distant sink predecessors.
// Each lane must have an actual physical JUMP reachable from every previous lane.
static void checkShortReplacementBeforeDeepDetour(bool extended_bypass, bool remote_predecessors = false)
{
    using namespace fpga;
    Mesh mesh;
    const int row = remote_predecessors ? 1 : 4;
    const Coord source{7, row}, anchor{8, row}, sink{9, row};
    const Coord incumbent_source{8, remote_predecessors ? 0 : 8};
    const Coord incumbent_sink{0, remote_predecessors ? 1 : 0};
    constexpr Coord bypass_tile{7, 0};
    constexpr int source_dst = 71, incumbent_dst = 73;
    auto task = connection(mesh, source, sink);
    const auto requester = mesh.line({source, anchor, {8, 2}, sink});
    auto &driver = mesh.cell(incumbent_source, "alternate_driver", {{"O", true}});
    auto &load = mesh.cell(incumbent_sink, "alternate_sink", {{"I0", false}});
    auto &net = mesh.net(driver, "O", load, "I0", "alternate_owner");
    auto victim = mesh.task(net, driver, load);
    Route original{mesh.pin(incumbent_source, output_local, true),
                   mesh.jump(incumbent_source, source, output_local, source_dst, 1, true),
                   mesh.jump(source, anchor, source_dst),
                   mesh.jump(anchor, incumbent_sink, anchor_node, incumbent_dst)};
    mesh.ground(original, incumbent_sink, incumbent_dst);
    Route bypass{original[0], original[1], mesh.jump(source, bypass_tile, source_dst, 75)};
    Coord before_sink = bypass_tile;
    if (extended_bypass)
    {
        constexpr std::array approach{
            Coord{6, 0}, Coord{6, 1}, Coord{5, 1}, Coord{4, 1},
            Coord{3, 1}, Coord{2, 1}, Coord{1, 1},
        };
        for (auto relay : approach)
        {
            bypass.push_back(mesh.jump(before_sink, relay, 75, 75, 6));
            before_sink = relay;
        }
    }
    bypass.push_back(mesh.jump(before_sink, incumbent_sink, 75, incumbent_dst));
    mesh.ground(bypass, incumbent_sink, incumbent_dst);
    constexpr std::array decoy{
        Coord{6, 3}, Coord{5, 3}, Coord{4, 3}, Coord{3, 3},
        Coord{2, 3}, Coord{1, 3}, Coord{1, 4}, Coord{2, 4},
        Coord{3, 4}, Coord{4, 4}, Coord{5, 4}, Coord{6, 4},
    };
    constexpr int decoy_dst = 90, lanes = 5;
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(source, decoy.front(), source_dst, decoy_dst + lane, lane);
        for (size_t tile = 1; tile < decoy.size(); ++tile)
            for (int incoming = 0; incoming < lanes; ++incoming)
                mesh.jump(decoy[tile - 1], decoy[tile], decoy_dst + incoming,
                          decoy_dst + lane, lane);
    }

    if (remote_predecessors)
        for (int x : {4, 5, 6})
        {
            const Coord remote{x, 7};
            const auto jump = mesh.jump(remote, incumbent_sink, decoy_dst, decoy_dst + x);
            mesh.arc(incumbent_sink, CB_NODE_DST, jump.dst, CB_NODE_LOCAL, input_local);
            for (int joint = 100; joint < 850; ++joint)
                mesh.arc(remote, CB_NODE_JOINT, joint, CB_NODE_SRC, jump.jump);
        }

    mesh.store(victim, original);
    mesh.finalize();
    mesh.router.route_preemption_enabled = true;
    require(mesh.router.routeNetTask(task),
            "replacement searched the long transit corridor before the short bypass");
    expectPath(mesh.route(task), requester);
    expectPath(mesh.route(victim), bypass);
    mesh.audit();
}

// Prefer the short replacement despite an angle-ranked exit into a valid long detour.
// Called by case33() to exercise the replacement proof's first depth pass.
// The long path needs a separate physical JUMP for every Tile it visits.
void checkReplacementTriesShortRouteBeforeDeepening()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{3, 3}, sink{7, 3}, victim_sink{8, 0};
    constexpr int detour_dst = 90;
    auto task = connection(mesh, source, sink);
    const auto proposed = mesh.line({source, {4, 3}, {6, 3}, sink});
    const auto victim = occupyJump(mesh, proposed[1]);
    constexpr Coord detour[]{{4, 2}, {5, 2}, {6, 2}, {7, 2}, {8, 2}, {8, 3},
                             {7, 3}, {6, 3}, {5, 3}, {5, 4}, {6, 4}, {7, 4},
                             {8, 4}, {8, 1}};
    mesh.jump(source, detour[0], victim.original[3].local, detour_dst);
    for (size_t i = 1; i < std::size(detour); ++i)
        mesh.jump(detour[i - 1], detour[i], detour_dst, detour_dst);
    mesh.jump(detour[std::size(detour) - 1], victim_sink, detour_dst,
              victim.original[victim.original.size() - 2].local);
    mesh.finalize();

    mesh.router.route_preemption_enabled = true;
    require(mesh.router.routeNetTask(task), "the shorter replacement did not admit the requester");
    expectPath(mesh.route(task), proposed);
    expectPath(mesh.route(victim.task), victim.bypass);
    mesh.audit();
}

// Share a Crossbar between unrelated input pins only after proving the owner's alternate Landing.
// Called by case33() with and without a path to the owner's existing pin.
void checkReplacementWithBothSinksOnOneCrossbar(bool has_bypass)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord requester_at{1, 4}, sink{8, 4};
    constexpr Coord owner_at{4, 7}, prefix{5, 6}, bypass_at{7, 6};
    constexpr int request_dst = 41, owner_dst = 42, bypass_dst = 43, joint = 63;
    auto request = connection(mesh, requester_at, sink);
    Route requested{mesh.pin(requester_at, output_local, true),
                    mesh.jump(requester_at, sink, output_local, request_dst, 0, true)};
    mesh.ground(requested, sink, request_dst, input_local, joint);

    auto &owner = mesh.cell(owner_at, "other_driver", {{"O", true}});
    auto &load = mesh.cell(sink, "other_input", {{"I1", false}});
    auto &net = mesh.net(owner, "O", load, "I1", "other_connection");
    const auto victim = mesh.task(net, owner, load, "I1");
    Route original{mesh.pin(owner_at, output_local, true),
                   mesh.jump(owner_at, prefix, output_local, anchor_node, 0, true),
                   mesh.jump(prefix, sink, anchor_node, owner_dst)};
    mesh.ground(original, sink, owner_dst, secondary_local, joint);

    Route replacement;
    if (has_bypass)
    {
        replacement = {original[0], original[1], original[2],
                       mesh.jump(sink, bypass_at, owner_dst),
                       mesh.jump(bypass_at, sink, anchor_node, bypass_dst)};
        mesh.ground(replacement, sink, bypass_dst, secondary_local);
    }
    mesh.tile(sink).tile_type->pin_map.nodes[{"LUT6", "I0", 7}].setBit(background_input);
    mesh.finalize();
    mesh.store(victim, original);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_preemption_enabled = true;
    std::string reason;
    const bool complete = router.routeWithDriverMoving(request, nullptr, &reason,
        nullptr, nullptr, nullptr, nullptr, /*fixed_endpoints=*/true);
    require(complete == has_bypass, "unexpected same-Crossbar Landing proof result: " + reason);
    if (complete)
        expectPath(mesh.route(request), requested);
    expectPath(mesh.route(victim), has_bypass ? replacement : original);
    require(router.pending_route_todo.empty(), "the other input was queued for routing");
    mesh.audit();
}

// Reconnect two logical inputs through their one physical pin after a detour.
// Called by case33() to exercise an alternate departure at the last retained arrival.
static void checkReplacementPreservesArrivalForSharedPin()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, sink{8, 4};
    constexpr Coord owner_source{4, 7}, branch{5, 6}, relay{7, 5}, bypass{7, 6};
    constexpr int request_dst = 41, relay_dst = 42, owner_dst = 43, bypass_dst = 44, joint = 63;
    auto request = connection(mesh, source, sink);
    Route requested{mesh.pin(source, output_local, true),
                    mesh.jump(source, sink, output_local, request_dst, 0, true)};
    mesh.ground(requested, sink, request_dst, input_local, joint);

    auto &driver = mesh.cell(owner_source, "shared_pin_driver", {{"O", true}});
    auto &first_load = mesh.cell(sink, "first_shared_input", {{"I1", false}});
    auto &second_load = mesh.cell(sink, "second_shared_input", {{"I1", false}}, false, "LUT6", 7);
    mesh.tile(sink).tile_type->pin_map.nodes[{"LUT6", "I1", 7}].setBit(secondary_local);
    auto &net = mesh.net(driver, "O", first_load, "I1", "shared_pin_connection");
    mesh.net(driver, "O", second_load, "I1", "shared_pin_connection");
    const auto first = mesh.task(net, driver, first_load, "I1");
    auto second = mesh.task(net, driver, second_load, "I1");
    Route original{mesh.pin(owner_source, output_local, true),
                   mesh.jump(owner_source, branch, output_local, anchor_node, 0, true),
                   mesh.jump(branch, relay, anchor_node, relay_dst),
                   mesh.jump(relay, sink, relay_dst, owner_dst)};
    mesh.ground(original, sink, owner_dst, secondary_local, joint);
    Route replacement{original[0], original[1], original[2], original[3],
                      mesh.jump(sink, bypass, owner_dst, bypass_dst, 1),
                      mesh.jump(bypass, sink, bypass_dst, bypass_dst)};
    mesh.ground(replacement, sink, bypass_dst, secondary_local);
    mesh.finalize();
    mesh.store(first, original);

    auto &router = mesh.router;
    require(router.reuseMovedConnection(second), "the two logical inputs do not share their physical pin");
    expectPath(mesh.route(second), original);
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_preemption_enabled = true;
    std::string reason;
    const bool complete = router.routeWithDriverMoving(request, nullptr, &reason,
        nullptr, nullptr, nullptr, nullptr, /*fixed_endpoints=*/true);
    require(complete, "could not reuse a replacement from the owner's retained arrival: " + reason);
    expectPath(mesh.route(request), requested);
    expectPath(mesh.route(first), replacement);
    expectPath(mesh.route(second), replacement);
    const auto &alias = mesh.route(second);
    require(alias.size() == 2 && alias.front().type == Wire::WIRE_FORK &&
                alias.front().to_node_type == CB_NODE_LOCAL && alias.front().to_node == secondary_local &&
                alias.back().shared, "the alias must follow the replacement at the original input pin");
    require(router.pending_route_todo.empty(), "a logical input sharing the replacement was queued");
    mesh.audit();
    const auto first_binding = net.findRouteBinding(first.from, first.to, first.from_port,
                                                    first.to_port, first.net_name);
    require(fpga::unrouteNetRoute(net, first_binding.index), "cannot remove one logical input from the shared pin");
    expectPath(mesh.route(second), replacement);
    expectPath(mesh.route(request), requested);
    mesh.audit();
}

// Check that an occupied Takeoff outside Landing range ends the fast trace at that start.
// Used by case33() for the out-of-range route.
void checkExhaustionOutsideLandingWindow()
{
    Mesh m;
    const Coord source{1, 4}, sink{9, 4};
    auto task = connection(m, source, sink);
    const auto proposed = m.line({source, {2, 4}, {5, 4}, {7, 4}, sink});
    const auto owner = occupyJump(m, proposed[1]);
    m.finalize();
    m.router.route_preemption_enabled = true;
    Route path;
    const auto before = work(Engine::backward_join);
    require(!fixedTrace(m, task, source, output_local, path, false, true) && path.empty(),
            "a failed remote trace restarted from a busy Takeoff");
    require(work(Engine::backward_join) == before && m.router.route_stats.preempt_success == 0,
            "exhausted remote trace attempted endpoint work");
    expectPath(m.route(owner.task), owner.original);
    require(fpga::unrouteNetRoute(*owner.task.net, owner.binding), "cannot free the control Takeoff");
    require(fixedTrace(m, task, source, output_local, path, false, true),
            "the proposed path could not reach Landing with a free Takeoff");
    expectPath(path, proposed);
    fpga::releaseRouteLeases(path);
    m.audit();
}

} // namespace

// Verify the Landing proof requirement for occupied endpoints across the range boundary.
// Used by runRoutingEngineRegression() for 3.3_endpoint_preemption_proof.
void case33()
{
    checkBoundedEndpointProof();
    checkUnprovedVictimPreservesBothRoutes();
    checkShortReplacementBeforeDeepDetour(false);
    checkShortReplacementBeforeDeepDetour(true);
    checkShortReplacementBeforeDeepDetour(/*extended_bypass=*/true, /*remote_predecessors=*/true);
    checkReplacementTriesShortRouteBeforeDeepening();
    checkReplacementWithBothSinksOnOneCrossbar(true);
    checkReplacementWithBothSinksOnOneCrossbar(false);
    checkReplacementPreservesArrivalForSharedPin();
    checkExhaustionOutsideLandingWindow();
}

} // namespace routing_engines
