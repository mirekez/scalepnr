#include "Mesh.h"

namespace routing_engines
{

// Route a real Basic trunk from its mapped output to the occupied sink entry.
// Used by 2.1_finish_to_local_also_preemption.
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
    routeReleasedTransit(m, victim.task, victim.bypass, false);
    expectPath(m.route(task), proposed);
    require(m.router.route_stats.preempt_success == 1, "Basic never preempted the exact Grounding");
    m.audit();
}

} // namespace routing_engines
