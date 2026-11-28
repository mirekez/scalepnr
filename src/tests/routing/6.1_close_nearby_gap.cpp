#include "Mesh.h"

namespace routing_engines
{

// Close a nearby GAP using local full search and preserve its retained suffix.
// Used by 6.1_close_nearby_gap.
void case61()
{
    Mesh m;
    auto task = connection(m, {1, 3}, {7, 3});
    const auto original = m.line({{1, 3}, {2, 3}, {4, 3}, {6, 3}, {7, 3}});
    const size_t binding = m.store(task, original);
    m.cut(task, binding, {4, 3}, original[3].jump);
    m.tile({4, 3}).cb_type->dst_src[landing_node].jump.clearBit(original[3].jump);
    Route proposed{original[0], original[1], original[2],
                   m.jump({4, 3}, {5, 5}, landing_node, landing_node, 0, false, 310),
                   m.jump({5, 5}, {6, 3}, landing_node)};
    proposed.insert(proposed.end(), original.end() - 3, original.end());
    m.finalize();
    const auto before = work(Engine::repair_full);
    require(fpga::repairNetRouteGaps(*task.net, binding), "local GAP repair failed");
    require(work(Engine::repair_full) > before, "local GAP did not enumerate full successors");
    expectPath(m.route(task), proposed);
    m.audit();
}

} // namespace routing_engines
