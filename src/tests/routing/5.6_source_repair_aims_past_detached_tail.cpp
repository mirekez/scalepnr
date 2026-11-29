#include "Mesh.h"

#include <array>

namespace routing_engines
{

void case56()
{
    Mesh mesh;
    constexpr Coord source{6, 8}, fork{5, 8}, island{0, 9}, sink{9, 0};
    auto task = connection(mesh, source, sink);
    const auto original = mesh.line({source, fork, island, sink});
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, fork, original[2].jump);
    mesh.tile(fork).cb_type->dst_src[landing_node].jump.clearBit(original[2].jump);

    const auto replacement = mesh.line({source, {8, 4}, sink},
                                       output_local, input_local, 1);
    constexpr std::array corridor{
        Coord{2, 8}, Coord{1, 8}, Coord{0, 7}, Coord{0, 6}, Coord{0, 5},
        Coord{0, 4}, Coord{0, 3}, Coord{0, 2}, Coord{0, 1}, Coord{1, 0},
        Coord{2, 0}, Coord{3, 0}, Coord{4, 0}, Coord{5, 0},
    };
    mesh.jump(source, corridor.front(), output_local, landing_node, 2, true);
    for (size_t index = 1; index < corridor.size(); ++index)
        mesh.jump(corridor[index - 1], corridor[index], landing_node);
    mesh.finalize();

    require(fpga::hasRouteGaps(mesh.route(task)), "the cut did not leave a retained island");
    require(fpga::repairNetRouteGaps(*task.net, binding, {}, 18, 20),
            "source Repair spent its allowance towards the disconnected island");
    expectPath(mesh.route(task), replacement);
    mesh.audit();
}
// Verify source Repair can replace a GAP through a free Takeoff aimed at the sink.
// Called by runRoutingEngineRegression() for 5.6_source_repair_aims_past_detached_tail.
// Each corridor jump has a separate physical departure and landing to exercise the search.

} // namespace routing_engines
