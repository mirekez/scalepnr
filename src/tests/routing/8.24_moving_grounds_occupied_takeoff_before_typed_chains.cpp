#include "Mesh.h"

#include <optional>

namespace routing_engines
{

static void checkPlacedTakeoffGrounding(bool overshooting_shortcut, bool free_takeoff)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord driver{3, 8}, landing{4, 9}, relay{8, 9}, approach{8, 4}, sink{3, 1};
    auto task = connection(mesh, driver, sink);
    auto expected = mesh.line({driver, landing, relay, approach, {7, 4},
                               {6, 3}, {5, 2}, {4, 1}, sink});

    constexpr Coord owner_source{1, 8}, owner_sink{7, 7};
    auto &source = mesh.cell(owner_source, "transit_driver", {{"O", true}});
    auto &target = mesh.cell(owner_sink, "transit_sink", {{"I0", false}});
    auto &net = mesh.net(source, "O", target, "I0", "transit_owner");
    const auto owner = mesh.task(net, source, target);
    constexpr int owner_dst = 70, load_dst = 71;
    Route original{mesh.pin(owner_source, output_local, true),
                   mesh.jump(owner_source, driver, output_local, owner_dst, 7, true),
                   mesh.jump(driver, landing, owner_dst, landing_node),
                   mesh.jump(landing, owner_sink, landing_node, load_dst, 7)};
    mesh.ground(original, owner_sink, load_dst);
    Route replacement{original[0], original[1],
                      mesh.jump(driver, owner_sink, owner_dst, load_dst, 8)};
    mesh.ground(replacement, owner_sink, load_dst);

    if (overshooting_shortcut)
    {
        constexpr Coord outside{9, 4};
        constexpr int shortcut_dst = 81;
        mesh.jump(approach, outside, landing_node, shortcut_dst, 1);
        mesh.jump(outside, sink, shortcut_dst, shortcut_dst, 1);
        mesh.arc(sink, CB_NODE_DST, shortcut_dst, CB_NODE_LOCAL, input_local);
    }
    else if (!free_takeoff)
    {
        constexpr int first_joint = 100, width = 4, levels = 7, decoy_dst = 73;
        mesh.jump({2, 2}, sink, 74, decoy_dst, 4);
        for (int lane = 0; lane < width; ++lane)
        {
            mesh.arc(sink, CB_NODE_JOINT, first_joint + lane, CB_NODE_LOCAL, input_local);
            mesh.arc(sink, CB_NODE_DST, decoy_dst, CB_NODE_JOINT,
                     first_joint + (levels - 1) * width + lane);
        }
        for (int depth = 1; depth < levels; ++depth)
            for (int from = 0; from < width; ++from)
                for (int to = 0; to < width; ++to)
                    mesh.arc(sink, CB_NODE_JOINT, first_joint + depth * width + from,
                             CB_NODE_JOINT, first_joint + (depth - 1) * width + to);
    }

    if (free_takeoff)
    {
        expected = mesh.line({driver, {9, 7}, {9, 4}, {7, 2}, sink},
                             output_local, input_local, 2);
        // The ordinary corridor cannot join the free first JUMP. Its next ingress leads to a dense dead end.
        constexpr int dead_lane = 160, lanes = 5;
        mesh.jump({2, 1}, sink, dead_lane, dead_lane, 6);
        mesh.arc(sink, CB_NODE_DST, dead_lane, CB_NODE_LOCAL, input_local);
        for (int x = 2; x >= 0; --x)
        {
            const int deeper_x = x == 0 ? 5 : x - 1;
            for (int lane = 0; lane < lanes; ++lane)
                for (int next = 0; next < lanes; ++next)
                    mesh.jump({deeper_x, 1}, {x, 1}, dead_lane + lane, dead_lane + next, next);
        }
        for (int x = 5; x < 9; ++x)
            for (int lane = 0; lane < lanes; ++lane)
                for (int next = 0; next < lanes; ++next)
                    mesh.jump({x + 1, 1}, {x, 1}, dead_lane + lane, dead_lane + next, next);
    }

    mesh.finalize();
    mesh.store(owner, original);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    Task enclosing_task = task;
    enclosing_task.net_name = "enclosing_move";
    std::optional<pnr::RouteDesign::ActiveRouteRequest> enclosing_move;
    if (!free_takeoff)
        enclosing_move.emplace(router, enclosing_task, true);
    pnr::RouteDesign::ActiveRouteRequest request(router, task, true);
    const auto before = work(Engine::backward_join);
    const bool complete = traceMovingConnection(router, task, true);
    const auto expansions = work(Engine::backward_join) - before;
    require(request.finish(complete), "the expected Grounding path was missed after " +
                                     std::to_string(expansions) + " reverse states");
    require(free_takeoff || expansions < full_search_states_per_hop,
            "the compact path spent the complete Grounding allowance for one approach");
    require(!enclosing_move || enclosing_move->finish(true),
            "the nested connection did not finish in its caller");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(owner), free_takeoff ? original : replacement);
    const size_t expected_preemptions = free_takeoff ? 0 : 1;
    require(router.pending_route_todo.empty() && router.route_stats.preempt_success == expected_preemptions,
            "the owner must keep its original route for a free Takeoff or have its bypass installed");
    mesh.audit();
}
// Check that free or occupied Takeoff selects the expected suffix and leaves the owner routed.
// Called by case824() and checkOccupiedTakeoffGrounding().

void checkOccupiedTakeoffGrounding(bool overshooting_shortcut)
{
    checkPlacedTakeoffGrounding(overshooting_shortcut, false);
}
// Test the occupied Takeoff and its synchronous owner replacement.
// Called by case824() and case825() with distinct competing Grounding paths.

void case824()
{
    checkOccupiedTakeoffGrounding(false);
    checkPlacedTakeoffGrounding(false, true);
}
// Check compact occupied Grounding and prefer a free Backward proof to an occupied Takeoff.
// Called by runRoutingEngineRegression() for 8.24_moving_grounds_occupied_takeoff_before_typed_chains.

} // namespace routing_engines
