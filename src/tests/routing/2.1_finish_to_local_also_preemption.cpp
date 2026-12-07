#include "Mesh.h"

namespace routing_engines
{

void case21()
{
    Mesh m;
    auto task = connection(m, {0, 4}, {8, 4});
    const auto proposed = m.line({{0, 4}, {2, 4}, {3, 4}, {4, 4}, {6, 4}, {8, 4}});
    const auto victim = occupyJump(m, proposed[proposed.size() - 3], true);
    m.finalize();
    m.router.route_preemption_enabled = true;
    require(m.router.routeNetTask(task), "Basic could not complete the mapped sink input");
    expectPath(m.route(task), proposed);
    expectPath(m.route(victim.task), victim.bypass);
    require(fpga::isRouteComplete(m.route(victim.task)) && m.router.pending_route_todo.empty(),
            "Grounding returned without completing its victim");
    require(m.router.route_stats.preempt_success == 1, "Basic never preempted the exact Grounding");
    m.audit();
}
// Route a Basic trunk through an occupied Grounding and verify the transit owner's replacement.
// Called by the numbered routing regression runner for 2.1_finish_to_local_also_preemption.

} // namespace routing_engines
