#include "Mesh.h"

namespace routing_engines
{

// Close the exact GAP only when its shared label allowance reaches the retained island.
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
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(original[4].jump);

    // Offer distinct exits from the cut DST into lanes that do not reach the retained island.
    const std::array<Coord, 9> decoy{{{2, 4}, {3, 4}, {4, 4}, {5, 4}, {6, 4},
                                      {7, 4}, {8, 4}, {9, 4}, {9, 5}}};
    for (int lane = 0; lane < 14; ++lane)
    {
        mesh.jump(cut, decoy.front(), landing_node, 64 + lane, lane);
        for (size_t i = 1; i < decoy.size(); ++i)
            mesh.jump(decoy[i - 1], decoy[i], 64 + lane, 64 + lane, lane);
    }

    const std::array<Coord, 7> route{{{0, 3}, {0, 4}, {0, 5}, {1, 6},
                                      {3, 8}, {6, 8}, island}};
    Route expected(original.begin(), original.begin() + 4);
    Coord previous = cut;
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

    const Route cut_route = mesh.route(task);
    require(!fpga::repairNetRouteGaps(*task.net, binding, {}, 3, 30),
            "GAP branches did not share the small allowance");
    require(fpga::hasRouteGaps(mesh.route(task)), "budget exhaustion removed the GAP");
    expectTrimmedGap(mesh.route(task), cut_route);
    mesh.audit();
    require(mesh.router.repairTaskGaps(task, binding, 256),
            "the full allowance did not reach the retained island");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}

} // namespace routing_engines
