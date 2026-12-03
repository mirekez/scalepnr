#include "Mesh.h"

namespace routing_engines
{

// Search from the cut DST and require the bridge to reach the island's retained DST.
// Called by case53RetainedIsland() for available, foreign-owned and wrong-DST arrivals.
// Each distractor has its own physical SRC and DST along the captured corridor.
static void checkRetainedIsland(bool blocked, bool use_retained_dst)
{
    Mesh mesh;
    const fpga::Coord driver{1, 4}, cut{1, 1}, island{8, 4}, sink{9, 5};
    const fpga::Coord first{0, 6}, relay{4, 6};
    auto task = connection(mesh, driver, sink);
    const auto original = mesh.line({driver, cut, island, sink});
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, original[2].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(original[2].jump);

    const std::array<fpga::Coord, 9> corridor{{{2, 4}, {3, 4}, {4, 4}, {5, 4}, {6, 4},
                                               {7, 4}, {8, 4}, {9, 4}, {9, 3}}};
    for (int lane = 0; lane < 14; ++lane)
    {
        mesh.jump(cut, corridor.front(), landing_node, 64 + lane, lane);
        for (size_t i = 1; i < corridor.size(); ++i)
            mesh.jump(corridor[i - 1], corridor[i], 64 + lane, 64 + lane, lane);
    }

    const int entry = use_retained_dst ? landing_node : 61;
    Route wanted{original[0], original[1], mesh.jump(cut, first, landing_node, 37),
                 mesh.jump(first, relay, 37, 38, 1, false, 12),
                 mesh.jump(relay, island, 38, entry, 2)};
    wanted.insert(wanted.end(), original.begin() + 3, original.end());
    std::optional<Transit> transit;
    if (blocked)
        transit = occupyJump(mesh, wanted[3]);
    mesh.finalize();
    const auto before = work(Engine::repair_fast);
    const bool complete = !blocked && use_retained_dst;
    const Route cut_route = mesh.route(task);
    require(fpga::repairNetRouteGaps(*task.net, binding, {}, 192, 30) == complete,
            "GAP Repair ignored the leased departure or exact island DST");
    if (complete)
    {
        require(work(Engine::repair_fast) > before, "the cut did not use angle-guided Repair");
        expectPath(mesh.route(task), wanted);
    }
    else
    {
        require(fpga::hasRouteGaps(mesh.route(task)), "failed Repair removed the GAP");
        expectTrimmedGap(mesh.route(task), cut_route);
        if (transit)
            expectPath(mesh.route(transit->task), transit->original);
    }

    mesh.audit();
}

// Check exact Repair of a far retained island through a free, occupied or wrong-DST bridge.
// Called by runRoutingEngineRegression() for 5.3_repair_retained_island.
void case53RetainedIsland()
{
    checkRetainedIsland(false, false);
    checkRetainedIsland(true, true);
    checkRetainedIsland(false, true);
}
} // namespace routing_engines
