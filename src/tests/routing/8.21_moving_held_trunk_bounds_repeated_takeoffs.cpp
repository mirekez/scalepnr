#include "Mesh.h"

#include <array>

namespace routing_engines
{

static void checkHeldTakeoffAllowance(bool has_later_takeoff)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(20, 12);
    constexpr Coord driver{5, 5}, sink{17, 5};
    constexpr int unmapped_output = 180;
    auto task = connection(mesh, driver, sink);
    constexpr std::array lane_path{
        Coord{6, 5}, Coord{7, 5}, Coord{8, 5}, Coord{8, 6}, Coord{7, 6},
        Coord{6, 6}, Coord{6, 7}, Coord{7, 7}, Coord{8, 7}, Coord{9, 7},
    };
    for (int lane = 0; lane < 4; ++lane)
        mesh.jump(driver, lane_path.front(), output_local, 70 + lane, lane, true);
    for (size_t hop = 1; hop < lane_path.size(); ++hop)
        for (int from = 0; from < 4; ++from)
            for (int to = 0; to < 4; ++to)
                mesh.jump(lane_path[hop - 1], lane_path[hop], 70 + from, 70 + to, to);
    // Every lane reaches the same Crossbar four times before it can enter a Grounding route.
    constexpr Coord repeated{10, 7};
    constexpr std::array turns{Coord{10, 8}, Coord{11, 7}, Coord{10, 6}};
    constexpr int first_visit = 90;
    for (int lane = 0; lane < 4; ++lane)
        mesh.jump(lane_path.back(), repeated, 70 + lane, first_visit);
    for (size_t visit = 0; visit < turns.size(); ++visit)
    {
        const int inbound = first_visit + static_cast<int>(2 * visit);
        mesh.jump(repeated, turns[visit], inbound, inbound + 1);
        mesh.jump(turns[visit], repeated, inbound + 1, inbound + 2);
    }
    constexpr int fourth_visit = first_visit + static_cast<int>(2 * turns.size());

    for (int row : {5, 6})
        for (int lane = 0; lane < (has_later_takeoff ? (row == 5 ? 10 : 0) : 12); ++lane)
        {
            const int anchor_dst = 100 + lane;
            const int terminal_dst = anchor_dst + (row - 5) * 12;
            mesh.jump(driver, {9, row}, unmapped_output, anchor_dst, lane, true);
            mesh.jump(repeated, {9, row}, fourth_visit, anchor_dst, lane);
            mesh.jump({9, row}, {14, row}, anchor_dst, anchor_dst, lane);
            mesh.jump({14, row}, sink, anchor_dst, terminal_dst, lane);
            mesh.arc(sink, CB_NODE_DST, terminal_dst, CB_NODE_LOCAL, input_local);
        }
    Route expected;
    if (has_later_takeoff)
    {
        expected.push_back(mesh.pin(driver, output_local, true));
        expected.push_back(mesh.jump(driver, {6, 6}, output_local, 180, 9, true));
        expected.push_back(mesh.jump({6, 6}, {9, 7}, 180, 181, 9));
        expected.push_back(mesh.jump({9, 7}, {14, 7}, 181, 182, 9));
        expected.push_back(mesh.jump({14, 7}, sink, 182, 183, 9));
        mesh.ground(expected, sink, 183);
    }
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_preemption_enabled = true;
    const auto before = work(Engine::forward_join);
    std::string reason;
    const bool complete = router.routeWithDriverMoving(
        task, nullptr, &reason, nullptr, nullptr, nullptr, nullptr, /*fixed_endpoints=*/true);
    const auto expanded = work(Engine::forward_join) - before;
    require(expanded > full_search_states_per_hop && expanded <= 2 * 32768,
            "the held trunk spent " + std::to_string(expanded) + " states on repeated Takeoff proofs");
    if (has_later_takeoff)
    {
        require(complete, "the free Takeoff phase stopped before a later usable branch");
        require(expanded > 16384 && expanded <= 32768,
                "the usable branch must need more than half the ordinary allowance");
        expectPath(mesh.route(task), expected);
    }
    else
    {
        require(!complete, "the held proof unexpectedly reached the sink");
        require(reason.contains("exhausted its shared Takeoff allowance"),
                "the held proof did not report its exhausted Takeoff allowance");
    }
    require(task.from->coord == driver && task.to->coord == sink && router.pending_route_todo.empty(),
            "the failed held proof changed endpoint placements or queued work");
    mesh.audit();
}
// Check the work limit with Grounding that exceeds the Tile visit limit and with a later free Takeoff.
// Called by case821() for the two endpoint fixtures.
// The loops add each lane's physical JUMPs and terminal arcs to separate Crossbars.

static void checkHeldTakeoffAfterReplacementRejection()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{2, 4}, sink{7, 4}, first{4, 4}, second{4, 3}, bypass{2, 2};
    constexpr Coord first_owner_driver{1, 3}, first_owner_sink{4, 5};
    constexpr Coord second_owner_driver{1, 5}, second_owner_sink{4, 1};
    constexpr int first_arrival = 32, second_arrival = 33, first_terminal = 40, second_terminal = 41;
    constexpr int first_owner_arrival = 61, second_owner_arrival = 62;
    constexpr int first_owner_terminal = 65, second_owner_terminal = 66, bypass_arrival = 70;
    auto task = connection(mesh, driver, sink);
    auto first_owner = connection(mesh, first_owner_driver, first_owner_sink);
    auto second_owner = connection(mesh, second_owner_driver, second_owner_sink);
    const auto first_takeoff = mesh.jump(driver, first, output_local, first_arrival, 0, true);
    const auto second_takeoff = mesh.jump(driver, second, output_local, second_arrival, 0, true);
    Route rejected{first_takeoff, mesh.jump(first, sink, first_arrival, first_terminal)};
    Route accepted{second_takeoff, mesh.jump(second, sink, second_arrival, second_terminal)};
    mesh.ground(rejected, sink, first_terminal);
    mesh.ground(accepted, sink, second_terminal);

    Route first_live{mesh.pin(first_owner_driver, output_local, true),
        mesh.jump(first_owner_driver, driver, output_local, first_owner_arrival, 0, true),
        mesh.jump(driver, first, first_owner_arrival, first_arrival),
        mesh.jump(first, first_owner_sink, first_arrival, first_owner_terminal)};
    mesh.ground(first_live, first_owner_sink, first_owner_terminal);
    Route second_live{mesh.pin(second_owner_driver, output_local, true),
        mesh.jump(second_owner_driver, driver, output_local, second_owner_arrival, 0, true),
        mesh.jump(driver, second, second_owner_arrival, second_arrival),
        mesh.jump(second, second_owner_sink, second_arrival, second_owner_terminal)};
    mesh.ground(second_live, second_owner_sink, second_owner_terminal);
    Route replacement{second_live[0], second_live[1],
        mesh.jump(driver, bypass, second_owner_arrival, bypass_arrival),
        mesh.jump(bypass, second_owner_sink, bypass_arrival, second_owner_terminal)};
    mesh.ground(replacement, second_owner_sink, second_owner_terminal);
    mesh.store(first_owner, first_live);
    mesh.store(second_owner, second_live);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_preemption_enabled = true;
    std::string reason;
    const bool complete = router.routeWithDriverMoving(task, nullptr, &reason, nullptr,
        nullptr, nullptr, nullptr, /*fixed_endpoints=*/true);
    require(complete, "the held trunk stopped at an unreplaceable Takeoff: " + reason);
    expectPath(mesh.route(task), accepted);
    expectPath(mesh.route(first_owner), first_live);
    expectPath(mesh.route(second_owner), replacement);
    require(task.from->coord == driver && task.to->coord == sink && router.pending_route_todo.empty(),
            "preemption changed the held placement or queued work");
    mesh.audit();
}
// Try the next complete held route after the first Takeoff's owner cannot be rerouted.
// Called by case821() for two occupied Takeoffs with different replacement results.

void case821()
{
    checkHeldTakeoffAllowance(false);
    checkHeldTakeoffAllowance(true);
    checkHeldTakeoffAfterReplacementRejection();
}
// Run the bounded and reachable held-driver controls.
// Called by runRoutingEngineRegression() for 8.21_moving_held_trunk_bounds_repeated_takeoffs.

} // namespace routing_engines
