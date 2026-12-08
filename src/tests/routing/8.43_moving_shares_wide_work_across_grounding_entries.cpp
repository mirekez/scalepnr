#include "Mesh.h"

#include <array>

namespace routing_engines
{

void case843()
{
    using namespace fpga;
    Mesh mesh(20, 18);
    constexpr Coord source{10, 3}, sink{10, 14}, turn{3, 9}, relocation{10, 15};
    constexpr std::array corridor{Coord{11, 9}, Coord{12, 9}, Coord{13, 9}, Coord{13, 10},
        Coord{13, 11}, Coord{12, 11}, Coord{11, 11}, Coord{11, 12}, Coord{11, 13}};
    constexpr int decoy = 16, transit = 80, lanes = 8, free_arrival = 74, relocation_arrival = 75;
    auto task = connection(mesh, source, sink);
    task.to->outline.fixed = true;
    for (size_t i = 1; i < corridor.size(); ++i)
        for (int from = 0; from < lanes; ++from)
            for (int to = 0; to < lanes; ++to)
                mesh.jump(corridor[i - 1], corridor[i], transit + from, transit + to, to);
    for (int from = 0; from < lanes; ++from)
        mesh.jump(corridor.back(), sink, transit + from, decoy);
    mesh.arc(sink, CB_NODE_DST, decoy, CB_NODE_LOCAL, input_local);

    Route expected{mesh.pin(source, output_local, true),
                   mesh.jump(source, turn, output_local, landing_node, 0, true),
                   mesh.jump(turn, sink, landing_node, free_arrival)};
    mesh.ground(expected, sink, free_arrival);
    mesh.packable(relocation);
    mesh.jump(relocation, sink, output_local, relocation_arrival, 0, true);
    mesh.arc(sink, CB_NODE_DST, relocation_arrival, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    std::string reason;
    const auto before = work(Engine::moving_trunk);
    require(mesh.router.routeWithDriverMoving(task, nullptr, &reason), reason);
    require(task.from->coord == source && task.to->coord == sink,
            "the wider placed proof spent its work before reaching the usable Grounding");
    require(work(Engine::moving_trunk) - before < 4000, "the placed proof entered the full relocation scan");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Check that a wider placed-driver retry shares its allowance across Grounding entries.
// Called by runRoutingEngineRegression() for 8.43_moving_shares_wide_work_across_grounding_entries.
// The corridor's lanes have separate physical JUMPs at every Crossbar.

} // namespace routing_engines
