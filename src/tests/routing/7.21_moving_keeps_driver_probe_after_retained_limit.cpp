#include "Mesh.h"

#include <array>

namespace routing_engines
{

// Check an immediate driver Takeoff and a bounded placed probe before sink relocation.
// Called by case721().
// The corridor needs two wired departures per Tile to exceed the placed probe allowance.
static void checkRetainedLimit(bool relocate, bool admitted = false)
{
    Mesh mesh;
    constexpr Coord source{0, 4}, fork{3, 4}, stable_at{5, 4};
    constexpr Coord waiting_at{8, 6}, alternate{4, 3};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &stable = mesh.cell(stable_at, "stable", {{"I0", false}});
    auto &waiting = mesh.cell(waiting_at, "waiting", {{"I0", false}}, relocate);
    driver.outline.fixed = true;
    waiting.outline.fixed = admitted;
    waiting.pnr_completed = admitted;
    auto &net = mesh.net(driver, "O", stable, "I0", "input");
    mesh.net(driver, "O", waiting, "I0", "input");
    const auto seed = mesh.task(net, driver, stable);
    auto branch = mesh.task(net, driver, waiting);
    branch.fanout = true;
    const auto trunk = mesh.line({source, fork, stable_at});
    Route expected;
    if (relocate)
    {
        mesh.packable(alternate);
        expected = {trunk[0], trunk[1], mesh.jump(fork, alternate, anchor_node)};
        mesh.ground(expected, alternate, anchor_node);
        // Let the original LOCAL have a real predecessor outside this source tree.
        Route isolated{mesh.jump({8, 7}, waiting_at, anchor_node)};
        mesh.ground(isolated, waiting_at, anchor_node);
    }
    else
        expected = mesh.line({source, waiting_at}, output_local, input_local, 1);

    constexpr std::array corridor{
        Coord{3, 5}, Coord{4, 5}, Coord{5, 5}, Coord{6, 5}, Coord{7, 5},
        Coord{7, 6}, Coord{6, 6}, Coord{5, 6}, Coord{4, 6}, Coord{3, 6},
        Coord{2, 6}, Coord{1, 6}, Coord{1, 7}, Coord{2, 7}, Coord{3, 7},
        Coord{4, 7}, Coord{5, 7}, Coord{6, 7},
    };
    constexpr int alternate_anchor = 33;
    mesh.jump(fork, corridor.front(), anchor_node);
    mesh.jump(fork, corridor.front(), anchor_node, alternate_anchor, 1);
    for (size_t index = 1; index < corridor.size(); ++index)
        for (int dst : {anchor_node, alternate_anchor})
        {
            mesh.jump(corridor[index - 1], corridor[index], dst);
            mesh.jump(corridor[index - 1], corridor[index], dst, alternate_anchor, 1);
        }
    mesh.finalize();
    mesh.store(seed, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    const auto before = work(Engine::moving_destination);
    if (relocate)
    {
        require(router.routeTaskOrFail(branch, "Moving destinations", true, true),
                "the retained search kept the destination from relocating");
        require(waiting.coord == alternate, "Moving selected the wrong destination");
        require(waiting.pnr_reopened == admitted && !waiting.pnr_completed,
                "Moving did not reopen the admitted fanout sink");
    }
    else
        require(pnr::route_detail::traceMovingConnection(router, branch, true,
                    pnr::route_detail::MovingForwardProbe::before_endpoint_relocation),
                "the retained search limit hid the free second Takeoff");
    const auto expanded = work(Engine::moving_destination) - before;
    const size_t max_states = relocate ? 32776 : 16;
    require(expanded > 0 && expanded <= max_states,
            "the placed probe spent " + std::to_string(expanded) +
                " states before reaching a legal fallback, limit " + std::to_string(max_states));
    expectPath(mesh.route(seed), trunk);
    expectPath(mesh.route(branch), expected);
    mesh.audit();
}

// Check free driver and occupied branch Takeoffs after retained Landing runs out of work.
// Called by case721().
// Every corridor lane provides physical predecessor choices for the next Tile.
static void checkRetainedLandingLimit(bool occupied_branch)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{0, 4}, far_branch{4, 1}, stable_at{9, 3};
    constexpr Coord sink{9, 4}, driver_relay{6, 4}, branch_relay{8, 4};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &stable = mesh.cell(stable_at, "stable", {{"I0", false}});
    auto &waiting = mesh.cell(sink, "waiting", {{"I0", false}});
    auto &net = mesh.net(driver, "O", stable, "I0", "input");
    mesh.net(driver, "O", waiting, "I0", "input");
    const auto seed = mesh.task(net, driver, stable);
    auto branch = mesh.task(net, driver, waiting);
    branch.fanout = true;
    const auto trunk = mesh.line({source, far_branch, {5, 1}, {6, 1},
                                 {7, 1}, {8, 1}, {9, 1}, {9, 2}, stable_at});
    Route takeoff;
    std::optional<Transit> owner;
    if (occupied_branch)
    {
        takeoff = {trunk[0], trunk[1], mesh.jump(far_branch, driver_relay, anchor_node),
                   mesh.jump(driver_relay, sink, anchor_node)};
        mesh.ground(takeoff, sink, anchor_node);
        owner = occupyJump(mesh, takeoff[2]);
    }
    else
        takeoff = mesh.line({source, driver_relay, sink}, output_local, input_local, 1);

    mesh.jump(far_branch, branch_relay, anchor_node);
    Route later_branch{mesh.jump(branch_relay, sink, anchor_node, 35, 2)};
    mesh.ground(later_branch, sink, 35, secondary_local);

    constexpr int first_arrival = 100, lanes = 12, decoy_dst = 70;
    mesh.jump({9, 5}, sink, first_arrival, decoy_dst, 3);
    mesh.arc(sink, CB_NODE_DST, decoy_dst, CB_NODE_LOCAL, input_local);
    for (int x = 3; x < 9; ++x)
        for (int lane = 0; lane < lanes; ++lane)
        {
            const auto edge = mesh.jump({x, 5}, {x + 1, 5},
                                        first_arrival + lane, first_arrival + lane, lane);
            for (int entry = 0; entry < lanes; ++entry)
                mesh.arc({x, 5}, CB_NODE_DST, first_arrival + entry, CB_NODE_SRC, edge.jump);
            if (lane == 0)
                for (int joint = 240; joint < 640; ++joint)
                    mesh.arc({x, 5}, CB_NODE_JOINT, joint, CB_NODE_SRC, edge.jump);
        }
    mesh.finalize();
    mesh.store(seed, trunk);

    auto &router = mesh.router;
    using namespace pnr::route_detail;
    router.moving_stage = true;
    router.moving_trunks_stage = !occupied_branch;
    router.route_preemption_enabled = occupied_branch;
    router.route_progress_stage = occupied_branch ? MOVING_DESTINATIONS_STAGE_INDEX : MOVING_TRUNKS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest active(router, branch, false);
    const auto probe = occupied_branch ? MovingForwardProbe::normal : MovingForwardProbe::before_endpoint_relocation;
    require(active.finish(traceMovingConnection(router, branch, true, probe)),
            "retained Landing exhausted its allowance and skipped a usable Takeoff");
    if (owner)
        expectPath(mesh.route(owner->task), owner->bypass);
    // Match the event showing that the fallback was needed after the retained Landing limit.
    // Called by any_of() for each decision recorded during this route.
    require(std::ranges::any_of(router.failure_decisions, [](const auto &decision)
    {
        return decision.contains("CONNECTION_END phase=retained_tree") &&
               decision.contains("docking_left=0") && decision.contains("success=false");
    }), "the retained trace did not exhaust its Landing allowance before the driver probe");
    expectPath(mesh.route(seed), trunk);
    expectPath(mesh.route(branch), takeoff);
    mesh.audit();
}

// Check that a long placed probe leaves work for Takeoff and for reopening an admitted sink.
// Called by runRoutingEngineRegression() for 7.21_moving_keeps_driver_probe_after_retained_limit.
void case721()
{
    checkRetainedLimit(false);
    checkRetainedLimit(true);
    checkRetainedLimit(true, true);
    checkRetainedLandingLimit(false);
    checkRetainedLandingLimit(true);
}

} // namespace routing_engines
