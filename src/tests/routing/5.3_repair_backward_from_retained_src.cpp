#include "Mesh.h"

namespace routing_engines
{

static void checkBackwardRepair(bool blocked, bool use_retained_dst)
{
    Mesh mesh;
    const fpga::Coord driver{1, 4}, cut{1, 1}, island{8, 4}, sink{9, 5};
    const fpga::Coord first{0, 6}, relay{4, 6};
    auto task = connection(mesh, driver, sink);
    const auto original = mesh.line({driver, cut, island, sink});
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, original[2].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].jump.clearBit(original[2].jump);

    const std::array<fpga::Coord, 9> corridor{{{2, 4}, {3, 4}, {4, 4}, {5, 4}, {6, 4},
                                               {7, 4}, {8, 4}, {9, 4}, {9, 3}}};
    for (int lane = 0; lane < 14; ++lane)
    {
        mesh.jump(driver, corridor.front(), output_local, 64 + lane, lane, true);
        for (size_t i = 1; i < corridor.size(); ++i)
            mesh.jump(corridor[i - 1], corridor[i], 64 + lane, 64 + lane, lane);
    }

    const int entry = use_retained_dst ? landing_node : 61;
    Route wanted{original.front(), mesh.jump(driver, first, output_local, 37, 0, true),
                 mesh.jump(first, relay, 37, 38, 1, false, 12),
                 mesh.jump(relay, island, 38, entry, 2),
                 mesh.jump(island, sink, entry, landing_node)};
    wanted.insert(wanted.end(), original.end() - 2, original.end());
    std::optional<Transit> transit;
    if (blocked)
        transit = occupyJump(mesh, wanted[3]);
    mesh.finalize();
    const auto before = work(Engine::repair_fast);
    require(mesh.router.repairTaskGaps(task, binding, 192) == !blocked,
            "reverse Repair did not respect the lease on its only bridge");
    if (transit)
        expectPath(mesh.route(transit->task), transit->original);
    else
    {
        require(work(Engine::repair_fast) > before, "the cut did not use angle-guided Repair");
        expectPath(mesh.route(task), wanted);
    }

    mesh.audit();
}
// Exercise a free, occupied or retained-entry reverse bridge on the same 10-by-10 mesh.
// Used by case53BackwardRepair().
// Each distractor lane has a distinct physical mapping and landing at each Tile it crosses.

void case53BackwardRepair()
{
    checkBackwardRepair(false, false);
    checkBackwardRepair(true, false);
    checkBackwardRepair(false, true);
}
// Prove backward Repair can join a private suffix to the fixed driver's mapped Takeoff.
// Used by runRoutingEngineRegression() for 5.3_repair_backward_from_retained_src.

} // namespace routing_engines
