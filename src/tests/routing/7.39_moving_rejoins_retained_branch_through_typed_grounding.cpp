#include "Mesh.h"

#include <array>

namespace routing_engines
{

static void checkRetainedDetour(bool remote)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(24, 28);
    constexpr Coord driver{5, 7}, anchor{12, 7}, sibling{12, 8};
    constexpr int returning_dst = 76;
    constexpr std::array same_crossbar_path{anchor, Coord{16, 5}, Coord{19, 3}, Coord{18, 0},
        Coord{14, 0}, Coord{10, 1}, Coord{8, 4}, Coord{10, 6}, anchor};
    constexpr std::array remote_path{anchor, Coord{19, 9}, Coord{19, 10}, Coord{18, 11},
        Coord{18, 12}, Coord{17, 13}, Coord{17, 14}, Coord{17, 16}, Coord{16, 17},
        Coord{16, 18}, Coord{14, 20}, Coord{13, 22}, Coord{12, 24}};
    const std::span<const Coord> detour = remote ? std::span<const Coord>{remote_path}
                                                : std::span<const Coord>{same_crossbar_path};
    const Coord sink = detour.back();
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    request.from->outline.fixed = request.to->outline.fixed = true;
    auto &other = mesh.cell(sibling, "completed_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, anchor, sibling});
    Route expected{trunk[0], trunk[1]};
    for (size_t index = 1; index < detour.size(); ++index)
        expected.push_back(mesh.jump(detour[index - 1], detour[index], landing_node,
                            index + 1 == detour.size() ? returning_dst : landing_node));
    mesh.ground(expected, sink, returning_dst);
    mesh.finalize();
    mesh.store(trunk_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    const auto before = work(Engine::backward_join);
    require(traceMovingConnection(router, request, true, MovingForwardProbe::before_endpoint_relocation),
            "the Fanout missed the seven-Tile detour to its retained DST");
    const size_t allowance = remote ? 5 * full_search_states_per_hop : 2 * initial_moving_placement_states;
    require(work(Engine::backward_join) - before <= allowance,
            "the retained detour exceeded the shared Grounding allowance");
    require(request.from->coord == driver && request.to->coord == sink && router.route_stats.preempt_success == 0,
            "the detour changed placement or cut an existing branch");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(trunk_task), trunk);
    mesh.audit();
}
// Rejoin a retained DST on the same Crossbar or a remote Crossbar through a seven-Tile detour.
// Called by case739() for the return and the remote approach after the typed Grounding fixture.
// Each JUMP connects a specific pair of numeric nodes, and the final arrival uses a distinct DST.

static void checkNearbyRetainedReturn(bool other_landing_on_sink)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(20, 20);
    constexpr Coord driver{12, 16}, anchor{12, 10}, sibling{12, 9}, turn{6, 10}, sink{13, 10};
    constexpr int grounding_dst = 76, sibling_dst = 77;
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    request.from->outline.fixed = request.to->outline.fixed = true;
    auto &other = mesh.cell(sibling, "completed_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*request.net, *request.from, other);
    Route trunk;
    if (other_landing_on_sink)
    {
        trunk = {mesh.pin(driver, output_local, true),
                 mesh.jump(driver, anchor, output_local, landing_node, 0, true),
                 mesh.jump(anchor, sink, landing_node, sibling_dst),
                 mesh.jump(sink, sibling, sibling_dst)};
        mesh.ground(trunk, sibling, landing_node);
        constexpr Coord first{14, 5}, second{19, 8}, third{19, 12};
        mesh.jump(sink, first, sibling_dst);
        mesh.jump(first, second, landing_node);
        mesh.jump(second, third, landing_node);
        mesh.jump(third, sink, landing_node, grounding_dst);
    }
    else
        trunk = mesh.line({driver, anchor, sibling});
    Route expected{trunk[0], trunk[1], mesh.jump(anchor, turn, landing_node),
                   mesh.jump(turn, sink, landing_node, grounding_dst)};
    mesh.ground(expected, sink, grounding_dst);
    mesh.finalize();
    mesh.store(trunk_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    const auto before = work(Engine::backward_join);
    require(traceMovingConnection(router, request, true, MovingForwardProbe::before_endpoint_relocation),
            "the Fanout missed the seven-Tile return from its neighboring retained DST");
    require(work(Engine::backward_join) - before <= full_search_states_per_hop,
            "the neighboring return exceeded the shared Grounding allowance");
    require(router.route_stats.preempt_success == 0, "the free return cut an existing branch");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(trunk_task), trunk);
    mesh.audit();
}
// Take the two-JUMP return even when a longer suffix can rejoin the sink Crossbar's DST.
// Called by case739() with and without a retained landing on the sink Crossbar.

static void checkNearBranchBeforeRemoteGrounding()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(24, 12);
    constexpr Coord driver{1, 3}, remote{4, 3}, relay{10, 3}, near{16, 5};
    constexpr Coord sibling{17, 4}, sink{20, 6}, approach{17, 5}, turn{18, 6};
    constexpr int finish = 76;
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "completed_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto seed = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, remote, relay, near, sibling});
    Route expected{trunk[0], trunk[1], trunk[2], trunk[3],
                   mesh.jump(near, approach, landing_node),
                   mesh.jump(approach, turn, landing_node),
                   mesh.jump(turn, sink, landing_node, finish)};
    mesh.ground(expected, sink, finish);
    for (int lane = 1; lane <= 12; ++lane)
        mesh.jump(near, approach, landing_node, 80 + lane, lane);
    mesh.finalize();
    mesh.store(seed, trunk);
    auto &router = mesh.router;
    router.moving_stage = true;
    require(traceMovingConnection(router, request, true, MovingForwardProbe::before_endpoint_relocation),
            "the nearby retained branch could not complete the placed Fanout");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(seed), trunk);
    const auto immediate = std::ranges::find_if(router.failure_decisions, [](const auto &decision)
    {
        return decision.contains("CONNECTION_END phase=retained_nearby");
    });
    // Find the one-JUMP pass before the multi-JUMP Forward suffix.
    // Called once per recorded decision by find_if().
    require(immediate != router.failure_decisions.end() && immediate->contains("expanded=4 "),
            immediate == router.failure_decisions.end() ? "the one-JUMP pass was missing" : *immediate);
    const auto remote_search = std::ranges::find_if(router.failure_decisions, [](const auto &decision)
    {
        return decision.contains("CONNECTION_END phase=remote_retained_grounding");
    });
    // Detect a backward probe that tried to find a farther retained DST.
    // Called once per recorded decision by find_if().
    require(remote_search == router.failure_decisions.end(),
            "the router spent Grounding work on the remote branch before taking the nearer route");
    mesh.audit();
}
// Check that a nearby three-JUMP suffix wins before the remote Grounding probe runs.
// Called by case739().
// Each decoy lane must have its own resolved JUMP and arrival.

void case739()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{0, 4}, branch{2, 4}, sibling{2, 2}, sink{9, 4};
    constexpr int first_joint = 36, relay_local = 70, second_joint = 37;
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    request.from->outline.fixed = request.to->outline.fixed = true;
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, branch, sibling});
    Route expected{trunk[0], trunk[1],
                   mesh.jump(branch, {2, 3}, landing_node),
                   mesh.jump({2, 3}, {8, 3}, landing_node),
                   mesh.jump({8, 3}, sink, landing_node),
                   mesh.pin(sink, input_local, false)};
    mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_JOINT, first_joint);
    mesh.arc(sink, CB_NODE_JOINT, first_joint, CB_NODE_LOCAL, relay_local);
    mesh.arc(sink, CB_NODE_LOCAL, relay_local, CB_NODE_JOINT, second_joint);
    mesh.arc(sink, CB_NODE_JOINT, second_joint, CB_NODE_LOCAL, input_local);

    constexpr std::array corridor{
        Coord{3, 4}, Coord{4, 4}, Coord{5, 4}, Coord{6, 4}, Coord{7, 4},
        Coord{7, 5}, Coord{6, 5}, Coord{5, 5}, Coord{4, 5}, Coord{3, 5},
        Coord{3, 6}, Coord{4, 6}, Coord{5, 6}, Coord{6, 6}, Coord{7, 6},
        Coord{7, 7}, Coord{6, 7}, Coord{5, 7},
    };
    constexpr int alternate_landing = 33;
    mesh.jump(branch, corridor.front(), landing_node);
    mesh.jump(branch, corridor.front(), landing_node, alternate_landing, 1);
    for (size_t index = 1; index < corridor.size(); ++index)
        for (int dst : {landing_node, alternate_landing})
        {
            mesh.jump(corridor[index - 1], corridor[index], dst);
            mesh.jump(corridor[index - 1], corridor[index], dst, alternate_landing, 1);
        }
    mesh.finalize();
    mesh.store(trunk_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    const auto before = work(Engine::moving_destination);
    require(pnr::route_detail::traceMovingConnection(router, request),
            "the Fanout could not join its retained branch through typed Grounding");
    require(work(Engine::moving_destination) - before < 100,
            "the placed proof explored the disconnected corridor before checking Grounding");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(trunk_task), trunk);
    auto &tile = mesh.tile(sink);
    require(tile.cb.joint_busy.nodes.testBit(first_joint) &&
                tile.cb.local_busy.nodes.testBit(relay_local) &&
                tile.cb.joint_busy.nodes.testBit(second_joint) && tile.isPinNodeLeased(input_local),
            "the typed Grounding did not claim every intermediate node and the input LOCAL");
    require(router.route_stats.preempt_success == 0, "the free proof cut an existing route");
    mesh.audit();
    checkRetainedDetour(false);
    checkRetainedDetour(true);
    checkNearbyRetainedReturn(false);
    checkNearbyRetainedReturn(true);
    checkNearBranchBeforeRemoteGrounding();
}
// Rejoin a retained Fanout through typed Grounding or a seven-Tile detour.
// Called by runRoutingEngineRegression() for 7.39_moving_rejoins_retained_branch_through_typed_grounding.
// The two-lane corridor models many distinct forward choices that cannot reach the sink.

} // namespace routing_engines
