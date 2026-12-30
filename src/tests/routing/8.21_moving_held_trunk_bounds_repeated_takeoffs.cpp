#include "Mesh.h"

#include <algorithm>
#include <array>

namespace routing_engines
{

// Exercise the held Takeoff budget after repeated failed continuations are skipped.
// Called by case821() for the two endpoint fixtures.
// The loops add each lane's physical JUMPs and terminal arcs to separate Crossbars.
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
    constexpr int lanes = 15;
    for (int lane = 0; lane < lanes; ++lane)
        mesh.jump(driver, lane_path.front(), output_local, 70 + lane, lane, true);
    for (size_t hop = 1; hop < lane_path.size(); ++hop)
        for (int from = 0; from < lanes; ++from)
            for (int to = 0; to < lanes; ++to)
                mesh.jump(lane_path[hop - 1], lane_path[hop], 70 + from, 70 + to, to);
    // Every lane reaches the same Crossbar four times before it can enter a Landing route.
    constexpr Coord repeated{10, 7};
    constexpr std::array turns{Coord{10, 8}, Coord{11, 7}, Coord{10, 6}};
    constexpr int first_visit = 90;
    for (int lane = 0; lane < lanes; ++lane)
        mesh.jump(lane_path.back(), repeated, 70 + lane, first_visit);
    for (size_t visit = 0; visit < turns.size(); ++visit)
    {
        const int inbound = first_visit + static_cast<int>(2 * visit);
        mesh.jump(repeated, turns[visit], inbound, inbound + 1);
        mesh.jump(turns[visit], repeated, inbound + 1, inbound + 2);
    }
    constexpr int fourth_visit = first_visit + static_cast<int>(2 * turns.size());

    const int first_row = has_later_takeoff ? 5 : 4;
    for (int row = first_row; row <= 6; ++row)
        for (int lane = 0; lane < 12; ++lane)
        {
            const int anchor_dst = 100 + lane;
            const int terminal_dst = anchor_dst + (row - 4) * 12;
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

// Try the next complete held route after the first Takeoff's owner cannot be rerouted.
// Called by case821() for two occupied Takeoffs with different replacement results.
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

// Check another occupied Landing before retrying an approach to the rejected cut.
// Called by case821() with held endpoints and with free or occupied Takeoff.
static void checkHeldLandingTriesDifferentCuts(bool occupied_takeoff)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{1, 4}, sink{8, 4}, blocked_owner{7, 2}, replaceable_owner{7, 6}, bypass{8, 6};
    constexpr int blocked_dst = 40, reachable_dst = 41, blocked_joint = 60, replaceable_joint = 61;
    constexpr int blocked_owner_dst = 42, replaceable_owner_dst = 43, bypass_dst = 44, third_input = 94;
    auto task = connection(mesh, driver, sink);
    constexpr Coord common_arrival{3, 4};
    constexpr int common_dst = 75;
    Route wanted{mesh.pin(driver, output_local, true)};
    const Coord departure = occupied_takeoff ? common_arrival : driver;
    const int departure_node = occupied_takeoff ? common_dst : output_local;
    if (occupied_takeoff)
        wanted.push_back(mesh.jump(driver, common_arrival, output_local, common_dst, 0, true));
    for (const Coord relay : {Coord{4, 4}, Coord{4, 5}})
    {
        mesh.jump(departure, relay, departure_node, anchor_node, 0, !occupied_takeoff);
        Route alternative{mesh.jump(relay, sink, anchor_node, blocked_dst)};
        mesh.ground(alternative, sink, blocked_dst, input_local, blocked_joint);
    }
    wanted.push_back(mesh.jump(departure, sink, departure_node, reachable_dst, 0, !occupied_takeoff));
    mesh.ground(wanted, sink, reachable_dst, input_local, replaceable_joint);

    auto &blocked_driver = mesh.cell(blocked_owner, "blocked_landing_driver", {{"O", true}});
    auto &first_load = mesh.cell(sink, "blocked_landing_input", {{"I1", false}});
    auto &first_net = mesh.net(blocked_driver, "O", first_load, "I1", "blocked_landing_owner");
    const auto first = mesh.task(first_net, blocked_driver, first_load, "I1");
    Route first_route{mesh.pin(blocked_owner, output_local, true),
                      mesh.jump(blocked_owner, sink, output_local, blocked_owner_dst, 0, true)};
    mesh.ground(first_route, sink, blocked_owner_dst, secondary_local, blocked_joint);
    constexpr Coord disconnected{9, 6};
    constexpr int disconnected_local = 180, disconnected_dst = 45;
    mesh.jump(disconnected, sink, disconnected_local, disconnected_dst, 0, true);
    mesh.arc(sink, CB_NODE_DST, disconnected_dst, CB_NODE_LOCAL, secondary_local);

    auto &replaceable_driver = mesh.cell(replaceable_owner, "replaceable_landing_driver", {{"O", true}});
    auto &second_load = mesh.cell(sink, "replaceable_landing_input", {{"I2", false}});
    mesh.tile(sink).tile_type->pin_map.nodes[{"LUT6", "I2", 3}].setBit(third_input);
    auto &second_net = mesh.net(replaceable_driver, "O", second_load, "I2", "replaceable_landing_owner");
    const auto second = mesh.task(second_net, replaceable_driver, second_load, "I2");
    Route second_route{mesh.pin(replaceable_owner, output_local, true),
                       mesh.jump(replaceable_owner, sink, output_local, replaceable_owner_dst, 0, true)};
    mesh.ground(second_route, sink, replaceable_owner_dst, third_input, replaceable_joint);
    Route alternate{second_route[0], second_route[1], mesh.jump(sink, bypass, replaceable_owner_dst, bypass_dst, 0),
                    mesh.jump(bypass, sink, bypass_dst, bypass_dst)};
    mesh.ground(alternate, sink, bypass_dst, third_input);
    std::optional<Transit> takeoff_owner;
    if (occupied_takeoff)
        takeoff_owner = occupyJump(mesh, wanted[1]);
    mesh.finalize();
    mesh.store(first, first_route);
    mesh.store(second, second_route);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_preemption_enabled = true;
    std::string reason;
    const bool complete = router.routeWithDriverMoving(task, nullptr, &reason, nullptr,
        nullptr, nullptr, nullptr, /*fixed_endpoints=*/true);
    require(complete, "held endpoints could not try the other occupied Landing: " + reason);
    // Verify the actual contested nodes and count repeated proofs of the same Landing.
    // Called by std::ranges::count_if() for both Takeoff variants.
    const auto failed_proofs = std::ranges::count_if(router.failure_decisions, [&](const auto &entry)
    {
        if (!entry.contains("TRUNK_LEASE_REJECT phase=replacement_proof") ||
            !entry.contains("occupied_landing=true") ||
            !entry.contains(occupied_takeoff ? "occupied_takeoff=true" : "occupied_takeoff=false"))
            return false;
        require(entry.contains("(8,4)/JOINT_60"), "the refusal omitted the blocked Landing JOINT");
        if (occupied_takeoff)
            require(entry.contains("(1,4)/SRC_512") && entry.contains("(3,4)/DST_75"),
                    "the refusal omitted the occupied Takeoff JUMP");
        return true;
    });
    require(failed_proofs == 1, "tried " + std::to_string(failed_proofs) +
            " rejected approaches before checking the other occupied Landing");
    expectPath(mesh.route(task), wanted);
    expectPath(mesh.route(first), first_route);
    expectPath(mesh.route(second), alternate);
    if (takeoff_owner)
        expectPath(mesh.route(takeoff_owner->task), takeoff_owner->bypass);
    mesh.audit();
}

// Run the bounded and reachable held-driver controls.
// Called by runRoutingEngineRegression() for 8.21_moving_held_trunk_bounds_repeated_takeoffs.
void case821()
{
    checkHeldTakeoffAllowance(false);
    checkHeldTakeoffAllowance(true);
    checkHeldTakeoffAfterReplacementRejection();
    checkHeldLandingTriesDifferentCuts(false);
    checkHeldLandingTriesDifferentCuts(true);
}

} // namespace routing_engines
