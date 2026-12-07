#include "Mesh.h"

#include <array>

namespace routing_engines
{

namespace
{

// Check that bounded Grounding proves the full path before the occupied Takeoff is cut.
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
    const auto proof = pnr::fastSearchToGroundingAnchor(
        m.tile(source), output_local, {}, m.tile(sink), NodeMask{0, 1} << input_local,
        -1, 5, false, {}, &index, true, true);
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
// Reject a candidate before cutting when its requester is routable and the victim has no replacement.
// Called by case33().

static void checkShortReplacementBeforeDeepDetour()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{7, 4}, landing{8, 4}, sink{9, 4};
    constexpr Coord incumbent_source{8, 8}, incumbent_sink{0, 0}, bypass_tile{7, 0};
    constexpr int source_dst = 71, incumbent_dst = 73;
    auto task = connection(mesh, source, sink);
    const auto requester = mesh.line({source, landing, {8, 2}, sink});
    auto &driver = mesh.cell(incumbent_source, "alternate_driver", {{"O", true}});
    auto &load = mesh.cell(incumbent_sink, "alternate_sink", {{"I0", false}});
    auto &net = mesh.net(driver, "O", load, "I0", "alternate_owner");
    auto victim = mesh.task(net, driver, load);
    Route original{mesh.pin(incumbent_source, output_local, true),
                   mesh.jump(incumbent_source, source, output_local, source_dst, 1, true),
                   mesh.jump(source, landing, source_dst),
                   mesh.jump(landing, incumbent_sink, landing_node, incumbent_dst)};
    mesh.ground(original, incumbent_sink, incumbent_dst);
    Route bypass{original[0], original[1], mesh.jump(source, bypass_tile, source_dst, 75),
                 mesh.jump(bypass_tile, incumbent_sink, 75, incumbent_dst)};
    mesh.ground(bypass, incumbent_sink, incumbent_dst);
    constexpr std::array decoy{
        Coord{6, 3}, Coord{5, 3}, Coord{4, 3}, Coord{3, 3},
        Coord{2, 3}, Coord{1, 3}, Coord{1, 4}, Coord{2, 4},
        Coord{3, 4}, Coord{4, 4}, Coord{5, 4}, Coord{6, 4},
    };
    constexpr int decoy_dst = 90, lanes = 4;
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(source, decoy.front(), source_dst, decoy_dst + lane, lane);
        for (size_t tile = 1; tile < decoy.size(); ++tile)
            for (int incoming = 0; incoming < lanes; ++incoming)
                mesh.jump(decoy[tile - 1], decoy[tile], decoy_dst + incoming,
                          decoy_dst + lane, lane);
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
// Prove the incumbent's short bypass before exploring the angle-ranked dead corridor.
// Called by case33().
// Each lane must have an actual physical JUMP reachable from every previous lane.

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
// Prefer the short replacement despite an angle-ranked exit into a valid long detour.
// Called by case33() to exercise the replacement proof's first depth pass.
// The long path needs a separate physical JUMP for every Tile it visits.

// Check that an occupied Takeoff outside Grounding range ends the fast trace at that start.
// Used by case33() for the out-of-range route.
void checkExhaustionOutsideGroundingWindow()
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
            "the proposed path could not reach Grounding with a free Takeoff");
    expectPath(path, proposed);
    fpga::releaseRouteLeases(path);
    m.audit();
}

} // namespace

// Verify the Grounding proof requirement for occupied endpoints across the range boundary.
// Used by runRoutingEngineRegression() for 3.3_endpoint_preemption_proof.
void case33()
{
    checkBoundedEndpointProof();
    checkUnprovedVictimPreservesBothRoutes();
    checkShortReplacementBeforeDeepDetour();
    checkReplacementTriesShortRouteBeforeDeepening();
    checkExhaustionOutsideGroundingWindow();
}

} // namespace routing_engines
