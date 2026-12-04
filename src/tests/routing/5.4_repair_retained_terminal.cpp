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

// Repair a retained terminal through a short detour beyond the Grounding window.
// Called by case54RetainedTerminal() with and without a competing long detour.
static void checkDetourOutsideGroundingWindow(bool long_detour)
{
    using namespace fpga;
    Mesh mesh;
    const Coord driver{6, 5}, relay{6, 4}, outside{1, 4}, sink{8, 4};
    constexpr int return_dst = 39;
    constexpr int relay_local = 41;
    auto task = connection(mesh, driver, sink);
    const Route original = mesh.line({driver, relay, sink});
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, relay, original[2].jump);
    mesh.tile(relay).cb_type->dst_src[landing_node].nodes.clearBit(original[2].jump);

    const Wire outward = mesh.jump(relay, outside, landing_node, landing_node, 1);
    mesh.tile(relay).cb_type->dst_src[landing_node].nodes.clearBit(outward.jump);
    mesh.arc(relay, CB_NODE_DST, landing_node, CB_NODE_LOCAL, relay_local);
    mesh.arc(relay, CB_NODE_LOCAL, relay_local, CB_NODE_SRC, outward.jump);
    const Wire back = mesh.jump(outside, relay, landing_node, return_dst, 2);
    const Wire last = mesh.jump(relay, sink, return_dst, landing_node, 3);
    if (long_detour)
    {
        constexpr int other_ingress = 40;
        mesh.jump(relay, {1, 5}, landing_node, landing_node, 2);
        mesh.jump({1, 5}, {1, 6}, landing_node);
        mesh.jump({1, 6}, {2, 6}, landing_node);
        mesh.jump({2, 6}, {4, 5}, landing_node);
        mesh.jump({4, 5}, sink, landing_node, other_ingress, 1);
        Route terminal;
        mesh.ground(terminal, sink, other_ingress);
    }
    mesh.finalize();

    const bool repaired = long_detour
        ? mesh.router.repairTaskGaps(task, binding)
        : fpga::repairNetRouteGaps(*task.net, binding);
    require(repaired,
            "GAP Repair never left the Grounding window for the only usable terminal approach");
    Route wanted{original[0], original[1], outward, back, last};
    wanted.insert(wanted.end(), original.end() - 2, original.end());
    expectPath(mesh.route(task), wanted);
    mesh.audit();
}

// Repair a cut whose retained prefix already used all three visits to the sink Tile.
// Called by case54RetainedTerminal() for the Moving Fanouts recovery path.
static void checkSaturatedSinkVisit()
{
    using namespace fpga;
    Mesh mesh;
    const Coord driver{1, 4}, sink{2, 4}, relay{3, 4}, detour{2, 3}, cut{3, 3};
    const Coord third_relay{3, 5};
    constexpr int old_dst = 45, second_dst = 46, replacement_dst = 47, third_dst = 48;
    auto task = connection(mesh, driver, sink);
    const Wire takeoff = mesh.jump(driver, sink, output_local, landing_node, 1, true);
    const Wire leave = mesh.jump(sink, relay, landing_node);
    const Wire second_visit = mesh.jump(relay, sink, landing_node, second_dst, 1);
    const Wire leave_again = mesh.jump(sink, third_relay, second_dst);
    const Wire third_visit = mesh.jump(third_relay, sink, landing_node, third_dst, 1);
    const Wire last_jump = mesh.jump(cut, sink, landing_node, old_dst, 1);
    Route original{mesh.pin(driver, output_local, true), takeoff, leave, second_visit, leave_again, third_visit,
                   mesh.jump(sink, detour, third_dst), mesh.jump(detour, cut, landing_node), last_jump};
    mesh.ground(original, sink, old_dst);
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, last_jump.jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(last_jump.jump);

    Route wanted{original.front(), takeoff, leave, second_visit, leave_again,
                 mesh.jump(third_relay, sink, landing_node, replacement_dst, 2)};
    mesh.ground(wanted, sink, replacement_dst);
    mesh.finalize();

    require(RouteRepair(*task.net, binding, {}, DEFAULT_ROUTE_REPAIR_STATES, 30, {}, {}, {})
                .run(nullptr, /*use_moving_fanout_recovery=*/true),
            "Moving Fanouts did not reopen a visit to the retained sink Tile");
    expectPath(mesh.route(task), wanted);
    mesh.audit();
}
// Reopen the last retained entrance to leave capacity for the sink pin.
// Called by case54RetainedTerminal().

// Exercise free and occupied exact GAP paths into a retained Grounding.
// Called by runRoutingEngineRegression() for 5.4_repair_retained_terminal.
void case54RetainedTerminal()
{
    checkRetainedTerminal(false);
    checkRetainedTerminal(true);
    checkDetourOutsideGroundingWindow(false);
    checkDetourOutsideGroundingWindow(true);
    checkSaturatedSinkVisit();
}

} // namespace routing_engines
