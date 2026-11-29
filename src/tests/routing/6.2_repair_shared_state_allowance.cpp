#include "Mesh.h"

namespace routing_engines
{

// Close the retained island through an earlier landing that needs the shared state allowance.
// Used by runRoutingEngineRegression() for 6.2_repair_shared_state_allowance.
// Each loop emits distinct physical jumps or wires on separate Crossbars.
void case62SharedRetainedAllowance()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{1, 4}, transit{0, 2}, fork{2, 1}, cut{2, 3}, island{9, 1}, sink{9, 2};
    auto task = connection(mesh, source, sink);
    const auto original = mesh.line({source, transit, fork, cut, island, sink});
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, original[4].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].jump.clearBit(original[4].jump);

    // Consume the ordinary driver search on distinct lanes that end outside the island.
    const std::array<Coord, 9> decoy{{{2, 4}, {3, 4}, {4, 4}, {5, 4}, {6, 4},
                                      {7, 4}, {8, 4}, {9, 4}, {9, 5}}};
    for (int lane = 0; lane < 14; ++lane)
    {
        mesh.jump(source, decoy.front(), output_local, 64 + lane, lane, true);
        for (size_t i = 1; i < decoy.size(); ++i)
            mesh.jump(decoy[i - 1], decoy[i], 64 + lane, 64 + lane, lane);
    }

    const std::array<Coord, 7> route{{{0, 3}, {0, 4}, {0, 5}, {1, 6},
                                      {3, 8}, {6, 8}, island}};
    Route expected{original[0], original[1], original[2]};
    Coord previous = fork;
    int arrival = landing_node;
    for (Coord tile : route)
    {
        const int next = tile == island ? landing_node : 49;
        expected.push_back(mesh.jump(previous, tile, arrival, next, 2));
        previous = tile;
        arrival = next;
    }

    expected.insert(expected.end(), original.begin() + 5, original.end());
    mesh.finalize();

    require(mesh.router.repairTaskGaps(task, binding, 128),
            "the retained landing needed eight of the 128 available states");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}

} // namespace routing_engines
