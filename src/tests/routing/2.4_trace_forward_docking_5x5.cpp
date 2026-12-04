#include "Mesh.h"

namespace routing_engines
{

static void stopWhenGroundingFails()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{0, 5}, first_arrival{4, 5}, sink{9, 5};
    const auto task = connection(mesh, source, sink);
    const auto first_jump = mesh.jump(source, first_arrival, output_local, landing_node, 0, true);
    mesh.jump(first_arrival, {6, 5}, landing_node);
    const auto alternate = mesh.line({source, {5, 8}, sink}, output_local, input_local, 1);
    mesh.finalize();

    NodeMask pins;
    pins.setBit(input_local);
    Route route;
    const auto trace = [&](size_t budget, const NodeMask *excluded = nullptr)
    {
        bool complete = false;
        const bool accepted = pnr::route_detail::traceFixedConnection(
            mesh.tile(source), mesh.tile(sink), output_local, *task.to,
            task.to_port, route, 80, false, {}, &complete, &mesh.router.route_stats,
            &mesh.router, task.net, false, task.from, task.from_port, task.net_name,
            pins, false, nullptr, false, false, excluded, {}, &budget);
        require(accepted == complete, "a rejected Grounding published a partial route");
        return complete;
    };
    // Run one fixed forward root with a given Grounding allowance and exit mask.
    // Called by stopWhenGroundingFails() for both failures and the alternate route control.

    for (const size_t budget : {size_t{128}, size_t{0}})
    {
        const auto fast_before = work(Engine::trace_forward);
        const auto docking_before = work(Engine::docking_backward);
        require(!trace(budget) && route.empty(), "forward trace resumed after failed Grounding");
        const auto &stats = mesh.router.route_stats;
        require(work(Engine::trace_forward) - fast_before == 2 &&
                    stats.exhausted_coord == first_arrival &&
                    stats.exhausted_type == CB_NODE_DST && stats.exhausted_node == landing_node,
                "forward trace did not end at its first in-window DST");
        require(budget != 0 || work(Engine::docking_backward) == docking_before,
                "Grounding searched with no states left");
    }

    NodeMask excluded;
    excluded.setBit(first_jump.jump);
    require(trace(128, &excluded), "alternate exit cannot reach the sink in a separate trace");
    expectPath(route, alternate);
    fpga::releaseRouteLeases(route);
    mesh.audit();
}
// Require a failed Grounding handoff to end the entire forward root.
// Called by case24().
// The loop runs two separate roots because each has its own allowance and visited states.

// Hand an angle-guided arrival to bounded Grounding at the five-Tile boundary.
// Used by 2.4_trace_forward_docking_5x5.
void case24()
{
    Mesh m;
    auto task = connection(m, {0, 5}, {9, 5});
    const auto proposed = m.line({{0, 5}, {2, 5}, {4, 5}, {1, 4}, {3, 4}, {7, 4}, {9, 5}});
    m.finalize();
    const auto fast_before = work(Engine::trace_forward);
    const auto docking_before = work(Engine::docking_backward);
    require(m.router.routeNetTask(task), "forward trace did not hand a landing to Grounding");
    expectPath(m.route(task), proposed);
    require(work(Engine::trace_forward) - fast_before == 3 &&
                work(Engine::docking_backward) > docking_before,
            "the forward trace did not stop at the first in-range landing");
    m.audit();
    stopWhenGroundingFails();
}
// Check the five-Tile handoff and a Grounding path that uses the eighth Tile.
// Called by runRoutingEngineRegression() for 2.4_trace_forward_docking_5x5.

} // namespace routing_engines
