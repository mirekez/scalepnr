#include "Mesh.h"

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
    auto index = m.router.backwardDockingIndex(sink, 5);
    const auto proof = pnr::dockGrounding(
        m.tile(source), output_local, {}, m.tile(sink), NodeMask{0, 1} << input_local,
        -1, 5, false, {}, &index, true, true);
    require(!proof.success && !proof.blocked_bridges.empty(),
            "Docking did not prove the occupied first jump");
    pnr::DockingResult exact;
    require(pnr::materializeDockingBridge(proof.blocked_bridges.front(), exact),
            "occupied first jump lacks a complete proof");
    expectPath(exact.fragments, proposed);
    expectPath(m.route(victim.task), victim.original);

    m.router.route_preemption_enabled = true;
    require(m.router.routeNetTask(task), "normal routing rejected Docking's valid proof");
    expectPath(m.route(task), proposed);
    expectPath(m.route(victim.task), victim.bypass);
    require(m.router.route_stats.preempt_success == 1, "proof did not drive an eligible cut");
    m.audit();
}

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
    const auto before = work(Engine::docking_backward);
    require(!fixedTrace(m, task, source, output_local, path, false, true) && path.empty(),
            "a failed remote trace restarted from a busy Takeoff");
    require(work(Engine::docking_backward) == before && m.router.route_stats.preempt_success == 0,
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
    checkExhaustionOutsideGroundingWindow();
}

} // namespace routing_engines
