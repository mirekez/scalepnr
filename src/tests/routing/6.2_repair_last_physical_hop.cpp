#include "Mesh.h"

namespace routing_engines
{

// Reach the retained sink only when the exact GAP allowance covers the final jump.
// Used by runRoutingEngineRegression() for 6.2_repair_last_physical_hop.
// Each lane is a separate physical exit with a distinct landing DST and a shared hop limit.
void case62LastPhysicalHop()
{
    Mesh m;
    const fpga::Coord source{2, 4}, branch{3, 4}, cut{4, 4}, sink{7, 4};
    const fpga::Coord detour{4, 5}, relay{5, 3};
    auto task = connection(m, source, sink);
    const auto original = m.line({source, branch, cut, sink});
    const size_t binding = m.store(task, original);
    m.cut(task, binding, cut, original[3].jump);
    m.tile(cut).cb_type->dst_src[landing_node].jump.clearBit(original[3].jump);

    // These physical exits reach a relay DST with no continuation to the sink.
    for (int lane = 0; lane < 12; ++lane)
    {
        m.jump(cut, detour, landing_node, 40 + lane, lane);
        m.jump(detour, relay, 40 + lane, landing_node);
    }

    Route proposed{original[0], original[1], original[2],
                   m.jump(cut, relay, landing_node, 60),
                   m.jump(relay, sink, 60, original[3].dst, 1)};
    proposed.insert(proposed.end(), original.end() - 2, original.end());
    m.finalize();

    const Route cut_route = m.route(task);
    require(!fpga::repairNetRouteGaps(*task.net, binding, {}, 64, 1),
            "GAP Repair crossed more than its one permitted physical jump");
    require(fpga::hasRouteGaps(m.route(task)), "hop exhaustion removed the GAP");
    expectPath(m.route(task), cut_route);
    m.audit();
    require(fpga::repairNetRouteGaps(*task.net, binding, {}, 64, 2),
            "GAP Repair missed the sink on its last permitted physical jump");
    expectPath(m.route(task), proposed);
    m.audit();
}

} // namespace routing_engines
