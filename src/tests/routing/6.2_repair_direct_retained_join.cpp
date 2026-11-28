#include "Mesh.h"

namespace routing_engines
{

// Rejoin a private SRC through a free landing one physical jump from the current DST.
// Used by runRoutingEngineRegression() for 6.2_repair_direct_retained_join.
// Each distractor needs its own physical SRC mapping, landing DST and lease check.
void case62DirectRetainedJoin()
{
    Mesh m;
    const fpga::Coord source{4, 2}, cut{5, 2}, tail{3, 4}, sink{5, 6};
    const fpga::Coord approach{4, 4}, detour{4, 5};
    auto task = connection(m, source, sink);
    const auto original = m.line({source, cut, tail, sink});
    const size_t binding = m.store(task, original);
    m.cut(task, binding, cut, original[2].jump);
    m.tile(cut).cb_type->dst_src[landing_node].jump.clearBit(original[2].jump);

    for (int lane = 0; lane < 12; ++lane)
        m.jump(approach, detour, landing_node, 40 + lane, lane);

    Route proposed{original.front(),
                   m.jump(source, approach, output_local, landing_node, 0, true),
                   m.jump(approach, tail, landing_node, 61),
                   m.jump(tail, sink, 61, landing_node)};
    proposed.insert(proposed.end(), original.end() - 2, original.end());
    m.finalize();
    const auto expanded = work(Engine::repair_full);
    require(fpga::repairNetRouteGaps(*task.net, binding, {}, 128, 20, {}),
            "Repair missed the free jump to its retained exit");
    expectPath(m.route(task), proposed);
    m.audit();
    require(work(Engine::repair_full) - expanded < 12,
            "Repair explored the unrelated exits before its direct join");
}

} // namespace routing_engines
