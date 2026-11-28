#include "Mesh.h"

namespace routing_engines
{

// Require exact, occupied first-jump proof in the reverse trace.
// Used by 1.4_trace_docking_5x5, with a regular wire-routing proof and a Moving execution.
void case14()
{
    using namespace fpga;
    Mesh m;
    const Coord driver{3, 3}, sink{7, 3};
    auto task = connection(m, driver, sink);
    const auto proposed = m.line({driver, {4, 3}, {6, 3}, sink});
    const auto owner = occupyJump(m, proposed[1]);
    m.finalize();
    m.router.route_preemption_enabled = true;
    auto index = m.router.backwardDockingIndex(sink, 5);
    unsigned blocked_probes = 0;
    const auto proved = pnr::traceBackwardToTakeoff(
        m.tile(sink), NodeMask{0, 1} << input_local, driver, index,
        {}, {}, nullptr, nullptr, 256, {},
        Engine::trace_backward,
        [&](Tile &tile, int src, Tile &landing, int dst, pnr::BackwardTakeoffChoice &choice)
        {
            if (tile.coord != driver || landing.coord != proposed[1].to ||
                src != proposed[1].jump || dst != proposed[1].dst)
                return false;
            ++blocked_probes;
            return m.router.routeOutTry(*task.from, tile, task.from->pos, "O", tile,
                                        src, choice, nullptr, nullptr, true);
        });
    require(proved.success && proved.takeoff_needs_preemption && blocked_probes == 1,
            "backward trace failed to prove the exact occupied Takeoff");
    expectPath(proved.fragments, proposed);
    expectPath(m.route(owner.task), owner.original);

    std::string reason;
    const bool completed = m.router.moveUnfinishedSource(task, nullptr, &reason);
    require(completed, reason);
    expectPath(m.route(task), proposed);
    expectPath(m.route(owner.task), owner.bypass);
    require(m.router.route_stats.preempt_success == 1 && m.router.pending_route_todo.empty(),
            "Takeoff owner was not repaired synchronously");
    m.audit();
}

} // namespace routing_engines
