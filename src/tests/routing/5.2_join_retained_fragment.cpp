#include "Mesh.h"

namespace routing_engines
{

// Use the angle-guided Repair engine outside the retained GAP's local window.
// Used by 5.2_join_retained_fragment.
void case52()
{
    Mesh m;
    auto task = connection(m, {0, 3}, {9, 3});
    const auto original = m.line({{0, 3}, {1, 3}, {2, 3}, {8, 3}, {9, 3}});
    const size_t binding = m.store(task, original);
    m.cut(task, binding, {2, 3}, original[3].jump);
    m.tile({2, 3}).cb_type->dst_src[landing_node].nodes.clearBit(original[3].jump);
    Route proposed{original[0], original[1], original[2],
                   m.jump({2, 3}, {3, 4}, landing_node),
                   m.jump({3, 4}, {6, 4}, landing_node), m.jump({6, 4}, {8, 3}, landing_node)};
    proposed.insert(proposed.end(), original.end() - 3, original.end());
    m.finalize();
    const auto before = work(Engine::repair_fast);
    require(fpga::repairNetRouteGaps(*task.net, binding), "angle-guided GAP repair failed");
    require(work(Engine::repair_fast) > before, "GAP repair did not use angle guidance outside the window");
    expectPath(m.route(task), proposed);
    m.audit();
}

} // namespace routing_engines
