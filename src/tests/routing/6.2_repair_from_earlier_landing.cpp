#include "Mesh.h"

namespace routing_engines
{

// Close a cut from an earlier connected DST when the driver cannot start a new trace.
// Used by case62EarlierLanding() on either side of the Docking distance.
// Each decoy lane has its own resolved landing at every physical Tile it crosses.
static void checkEarlierLanding(fpga::Coord island, fpga::Coord sink)
{
    Mesh mesh;
    const fpga::Coord source{1, 4}, transit{0, 2}, fork{2, 1}, cut{2, 3}, relay{4, 2};
    auto task = connection(mesh, source, sink);
    const auto original = mesh.line({source, transit, fork, cut, island, sink});
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, original[4].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].jump.clearBit(original[4].jump);

    // East is closer to the island and has lower numeric SRCs than the retained Takeoff.
    const std::array<fpga::Coord, 9> corridor{{{2, 4}, {3, 4}, {4, 4}, {5, 4}, {6, 4},
                                               {7, 4}, {8, 4}, {9, 4}, {9, 5}}};
    for (int lane = 0; lane < 14; ++lane)
    {
        mesh.jump(source, corridor.front(), output_local, 64 + lane, lane, true);
        for (size_t i = 1; i < corridor.size(); ++i)
            mesh.jump(corridor[i - 1], corridor[i], 64 + lane, 64 + lane, lane);
    }

    Route wanted{original[0], original[1], original[2],
                 mesh.jump(fork, relay, landing_node, 47, 1),
                 mesh.jump(relay, island, 47, landing_node, 2)};
    wanted.insert(wanted.end(), original.begin() + 5, original.end());
    mesh.finalize();

    const auto before = work(Engine::repair_fast);
    require(mesh.router.repairTaskGaps(task, binding, 192), "the earlier live DST did not close the GAP");
    require(work(Engine::repair_fast) > before, "the earlier fork did not use angle-guided Repair");
    expectPath(mesh.route(task), wanted);
    mesh.audit();
}

// Exercise the same earlier-fork angle search at three and seven Tiles from the island.
// Used by runRoutingEngineRegression() for 6.2_repair_from_earlier_landing.
void case62EarlierLanding()
{
    checkEarlierLanding({9, 1}, {9, 2});
    checkEarlierLanding({5, 1}, {5, 2});
}

} // namespace routing_engines
