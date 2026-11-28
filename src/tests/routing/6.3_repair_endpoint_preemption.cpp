#include "Mesh.h"

namespace routing_engines
{

// Repair a retained GAP only after proving the exact blocked terminal ingress.
// Used by 6.3_repair_endpoint_preemption.
void case63()
{
    Mesh m;
    auto task = connection(m, {2, 3}, {8, 3});
    const auto original = m.line({{2, 3}, {3, 3}, {4, 3}, {7, 3}, {8, 3}});
    const size_t binding = m.store(task, original);
    m.cut(task, binding, {7, 3}, original[4].jump);
    m.tile({7, 3}).cb_type->dst_src[landing_node].jump.clearBit(original[4].jump);
    Route proposed{original[0], original[1], original[2], original[3],
                   m.jump({7, 3}, {6, 4}, landing_node),
                   m.jump({6, 4}, {8, 3}, landing_node, 38, 1)};
    m.ground(proposed, {8, 3}, 38);
    const auto owner = occupyJump(m, proposed[5], true);
    m.finalize();
    m.router.route_preemption_enabled = true;
    require(m.router.repairTaskGaps(task, binding), "Repair did not prove the blocked new Grounding");
    expectPath(m.route(task), proposed);
    expectPath(m.route(owner.task), owner.bypass);
    require(m.router.route_stats.preempt_success == 1 &&
                m.router.pending_route_todo.empty(), "Repair returned before its endpoint cut was repaired");
    m.audit();
}

} // namespace routing_engines
