#include "Mesh.h"

namespace routing_engines
{

// Reconnect the cut DST to the retained terminal through a free or foreign-owned bridge.
// Called by case54RetainedTerminal() for both ownership controls.
// Each distractor lane has its own physical SRC mapping and landing DST.
static void checkRetainedTerminal(bool blocked)
{
    Mesh mesh;
    const fpga::Coord driver{1, 4}, cut{1, 1}, sink{8, 4};
    const fpga::Coord first{0, 6}, relay{4, 6};
    auto task = connection(mesh, driver, sink);
    const auto original = mesh.line({driver, cut, sink});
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

    Route wanted{original[0], original[1], mesh.jump(cut, first, landing_node, 37),
                 mesh.jump(first, relay, 37, 38, 1, false, 12),
                 mesh.jump(relay, sink, 38, landing_node, 2)};
    wanted.insert(wanted.end(), original.end() - 2, original.end());
    std::optional<Transit> transit;
    if (blocked)
        transit = occupyJump(mesh, wanted[3]);
    mesh.finalize();
    const auto expanded = work(Engine::repair_fast);
    const Route cut_route = mesh.route(task);
    require(fpga::repairNetRouteGaps(*task.net, binding, {}, 192, 30) == !blocked,
            "Repair did not respect the free and occupied terminal approaches");
    if (transit)
    {
        require(fpga::hasRouteGaps(mesh.route(task)), "occupied terminal approach removed the GAP");
        expectTrimmedGap(mesh.route(task), cut_route);
        expectPath(mesh.route(transit->task), transit->original);
    }
    else
    {
        require(work(Engine::repair_fast) > expanded, "the far GAP did not use angle-guided Repair");
        expectPath(mesh.route(task), wanted);
    }

    mesh.audit();
}

// Exercise free and occupied exact GAP paths into a retained Grounding.
// Called by runRoutingEngineRegression() for 5.4_repair_retained_terminal.
void case54RetainedTerminal()
{
    checkRetainedTerminal(false);
    checkRetainedTerminal(true);
}

} // namespace routing_engines
