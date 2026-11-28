#include "Mesh.h"

namespace routing_engines
{

// Finish a cut trunk within three jumps when earlier free exits cannot reach its sink in time.
// Used by runRoutingEngineRegression() for 6.2_repair_last_physical_hop.
// Each lane is a separate physical exit with a distinct landing DST and a shared hop limit.
void case62LastPhysicalHop()
{
    Mesh m;
    const fpga::Coord source{2, 4}, branch{3, 4}, cut{4, 4}, sink{7, 4};
    const fpga::Coord detour{3, 5}, relay{5, 3};
    auto task = connection(m, source, sink);
    const auto original = m.line({source, branch, cut, sink});
    const size_t binding = m.store(task, original);
    m.cut(task, binding, cut, original[3].jump);
    m.tile(cut).cb_type->dst_src[landing_node].jump.clearBit(original[3].jump);

    // These physical exits need two further jumps after landing on detour.
    for (int lane = 0; lane < 12; ++lane)
    {
        m.jump(branch, detour, landing_node, 40 + lane, lane);
        m.jump(detour, relay, 40 + lane, landing_node);
    }

    Route proposed{original[0], original[1],
                   m.jump(branch, relay, landing_node, 60),
                   m.jump(relay, sink, 60, 61, 1)};
    m.ground(proposed, sink, 61);
    m.finalize();

    require(fpga::repairNetRouteGaps(*task.net, binding, {}, 24, 3, {}),
            "Repair spent its labels on landings that cannot finish within the last hop");
    expectPath(m.route(task), proposed);
    m.audit();
}

} // namespace routing_engines
