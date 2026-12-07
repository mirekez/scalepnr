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
    for (int lane = 0; lane < 4; ++lane)
        mesh.arc(lane_path.back(), CB_NODE_DST, 70 + lane, CB_NODE_LOCAL, 181 + lane);

    for (int row : {5, 6})
        for (int lane = 0; lane < (has_later_takeoff ? (row == 5 ? 10 : 0) : 12); ++lane)
        {
            const int anchor_dst = 100 + lane;
            const int terminal_dst = anchor_dst + (row - 5) * 12;
            mesh.jump(driver, {9, row}, unmapped_output, anchor_dst, lane, true);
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
// Check the work limit with disconnected Grounding and with a later free Takeoff.
// Called by case821() for the two endpoint fixtures.
// The loops add each lane's physical JUMPs and terminal arcs to separate Crossbars.

void case821()
{
    checkHeldTakeoffAllowance(false);
    checkHeldTakeoffAllowance(true);
}
// Run the bounded and reachable held-driver controls.
// Called by runRoutingEngineRegression() for 8.21_moving_held_trunk_bounds_repeated_takeoffs.

} // namespace routing_engines
