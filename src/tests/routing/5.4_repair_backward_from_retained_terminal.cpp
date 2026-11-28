#include "Mesh.h"

namespace routing_engines
{

static void checkRetainedTerminal(bool blocked)
{
    Mesh mesh;
    const fpga::Coord driver{1, 4}, cut{1, 1}, sink{8, 4};
    const fpga::Coord first{0, 6}, relay{4, 6};
    auto task = connection(mesh, driver, sink);
    const auto original = mesh.line({driver, cut, sink});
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

    Route wanted{original.front(), mesh.jump(driver, first, output_local, 37, 0, true),
                 mesh.jump(first, relay, 37, 38, 1, false, 12),
                 mesh.jump(relay, sink, 38, landing_node, 2)};
    wanted.insert(wanted.end(), original.end() - 2, original.end());
    std::optional<Transit> transit;
    if (blocked)
        transit = occupyJump(mesh, wanted[2]);
    mesh.finalize();
    const auto expanded = work(Engine::repair_fast);
    require(mesh.router.repairTaskGaps(task, binding, 192) == !blocked,
            "Repair did not reconnect the private terminal through its free predecessor");
    if (transit)
        expectPath(mesh.route(transit->task), transit->original);
    else
    {
        require(work(Engine::repair_fast) > expanded, "the cut did not use backward angle Repair");
        expectPath(mesh.route(task), wanted);
    }

    mesh.audit();
}
// Exercise the free and occupied reverse bridge to a detached Grounding.
// Used by case54BackwardTerminal().
// Each distractor lane has its own physical SRC mappings and landing DSTs.

static void checkDriverTakeoffFirst()
{
    Mesh mesh;
    const fpga::Coord driver{1, 4}, cut{1, 1}, sink{8, 4}, approach{2, 4}, detour{1, 5};
    auto task = connection(mesh, driver, sink);
    const auto original = mesh.line({driver, cut, sink});
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, original[2].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].jump.clearBit(original[2].jump);

    mesh.jump(driver, detour, output_local, 56, 0, true);
    mesh.jump(detour, driver, 56, 57, 0);
    mesh.jump(driver, approach, 57, 64, 2);
    mesh.jump(approach, sink, 64, landing_node, 3);
    Route wanted{original.front(), mesh.jump(driver, approach, output_local, 65, 1, true),
                 mesh.jump(approach, sink, 65, landing_node, 3)};
    wanted.insert(wanted.end(), original.end() - 2, original.end());
    mesh.finalize();

    require(mesh.router.repairTaskGaps(task, binding, 192), "Repair missed a free Takeoff");
    expectPath(mesh.route(task), wanted);
    mesh.audit();
}
// Finish at the driver's mapped output before following a transit SRC in that Tile.
// Used by case54BackwardTerminal().

void case54BackwardTerminal()
{
    checkRetainedTerminal(false);
    checkRetainedTerminal(true);
    checkDriverTakeoffFirst();
}
// Verify backward Repair can start at a leased Grounding entry with no retained SRC.
// Used by runRoutingEngineRegression() for 5.4_repair_backward_from_retained_terminal.

} // namespace routing_engines
