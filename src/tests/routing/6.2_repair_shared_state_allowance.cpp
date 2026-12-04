#include "Mesh.h"

namespace routing_engines
{

static void checkSeveralIslandArrivals(bool terminal_local)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{1, 4}, cut{3, 4}, relay{5, 4}, island{7, 4};
    const Coord sink = terminal_local ? island : Coord{9, 4};
    auto task = connection(mesh, source, sink);
    const auto original = terminal_local ? mesh.line({source, cut, sink})
                                         : mesh.line({source, cut, island, sink});
    const auto binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, original[2].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(original[2].jump);

    const Coord decoy{3, 5};
    const auto first_decoy = mesh.jump(cut, decoy, landing_node);
    mesh.jump(decoy, {3, 6}, landing_node);
    mesh.jump({3, 6}, {3, 7}, landing_node);

    const auto first_valid = mesh.jump(cut, relay, landing_node);
    require(first_decoy.jump < first_valid.jump, "the isolated exit must be tried first");
    constexpr int valid_arrival = 41;
    const auto finish_valid = mesh.jump(relay, island, landing_node, valid_arrival);
    mesh.jump({8, 5}, island, landing_node);

    Route expected{original[0], original[1], first_valid, finish_valid};
    if (terminal_local)
        mesh.ground(expected, sink, valid_arrival);
    else
    {
        mesh.arc(island, CB_NODE_DST, valid_arrival, CB_NODE_SRC, original[3].jump);
        expected.insert(expected.end(), original.begin() + 3, original.end());
    }
    mesh.finalize();
    auto index = mesh.router.backwardDockingIndex(island, FULL_SEARCH_RADIUS);
    pnr::Docking::prepareBackwardTrace(index);

    require(mesh.router.repairTaskGaps(task, binding, 4),
            terminal_local ? "an isolated branch consumed the GAP budget for a retained LOCAL"
                           : "an isolated branch consumed the GAP budget for a retained SRC");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Reach a retained SRC or input LOCAL with two legal incoming DSTs under a short shared allowance.
// Called by case62SharedRetainedAllowance().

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
    checkSeveralIslandArrivals(false);
    checkSeveralIslandArrivals(true);
}
// Close the exact GAP only when its shared label allowance reaches the retained island.
// Used by runRoutingEngineRegression() for 6.2_repair_shared_state_allowance.
// Each loop emits distinct physical jumps or wires on separate Crossbars.

} // namespace routing_engines
