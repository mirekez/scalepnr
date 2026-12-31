#include "Mesh.h"

#include <algorithm>
#include <array>

namespace routing_engines
{

// Check that a fixed retrace tries another single occupied Landing after a refused replacement.
// Called by case856().
static void checkFreeTakeoffToOccupiedLanding()
{
    using namespace fpga;
    Mesh mesh(10, 10);
    constexpr Coord old_driver{8, 3}, driver{2, 3}, occupied_approach{7, 3}, free_approach{7, 4}, sink{9, 3};
    constexpr Coord landing_driver{8, 2}, blocked_driver{9, 2}, extra_driver{9, 4};
    constexpr int occupied_dst = 16, alternate_dst = 48, shared_joint = 63;
    constexpr int refused_dst = 35, refused_joint = 64, blocked_local = 22;
    constexpr int combined_dst = 42, extra_joint = 65, extra_local = 23;
    auto request = connection(mesh, old_driver, sink);
    request.to->outline.fixed = true;
    mesh.packable(driver);
    const auto contested = mesh.jump(driver, occupied_approach, output_local, anchor_node, 0, true);
    const auto first_owner = occupyJump(mesh, contested);

    auto &sender = mesh.cell(landing_driver, "landing_owner", {{"O", true}});
    auto &receiver = mesh.cell(sink, "landing_receiver", {{"I1", false}});
    auto &net = mesh.net(sender, "O", receiver, "I1", "landing_owner");
    const auto landing_owner = mesh.task(net, sender, receiver, "I1");
    Route original{mesh.pin(landing_driver, output_local, true),
                   mesh.jump(landing_driver, sink, output_local, 75, 0, true)};
    mesh.ground(original, sink, 75, secondary_local, shared_joint);
    Route bypass{original[0], original[1]};
    mesh.ground(bypass, sink, 75, secondary_local);
    mesh.store(landing_owner, original);

    auto &blocked_sender = mesh.cell(blocked_driver, "blocked_owner", {{"O", true}});
    auto &blocked_receiver = mesh.cell(sink, "blocked_receiver", {{"I1", false}}, false, "LUT6", 4);
    mesh.tile(sink).tile_type->pin_map.nodes[{"LUT6", "I1", 4}].setBit(blocked_local);
    auto &blocked_net = mesh.net(blocked_sender, "O", blocked_receiver, "I1", "blocked_owner");
    const auto blocked_owner = mesh.task(blocked_net, blocked_sender, blocked_receiver, "I1");
    Route blocked{mesh.pin(blocked_driver, output_local, true),
                  mesh.jump(blocked_driver, sink, output_local, 77, 0, true)};
    mesh.ground(blocked, sink, 77, blocked_local, refused_joint);
    mesh.store(blocked_owner, blocked);

    auto &extra_sender = mesh.cell(extra_driver, "extra_landing_owner", {{"O", true}});
    auto &extra_receiver = mesh.cell(sink, "extra_landing_sink", {{"I2", false}});
    mesh.tile(sink).tile_type->pin_map.nodes[{"LUT6", "I2", 3}].setBit(extra_local);
    auto &extra_net = mesh.net(extra_sender, "O", extra_receiver, "I2", "extra_landing_owner");
    const auto extra_owner = mesh.task(extra_net, extra_sender, extra_receiver, "I2");
    Route extra{mesh.pin(extra_driver, output_local, true),
                mesh.jump(extra_driver, sink, output_local, 78, 0, true)};
    mesh.ground(extra, sink, 78, extra_local, extra_joint);
    Route extra_bypass{extra[0], extra[1]};
    mesh.ground(extra_bypass, sink, 78, extra_local);
    mesh.store(extra_owner, extra);

    mesh.jump(occupied_approach, sink, anchor_node, occupied_dst);
    mesh.arc(sink, CB_NODE_DST, occupied_dst, CB_NODE_JOINT, shared_joint);
    Route expected{mesh.pin(driver, output_local, true),
                   mesh.jump(driver, {2, 4}, output_local, anchor_node, 0, true),
                   mesh.jump({2, 4}, {5, 4}, anchor_node),
                   mesh.jump({5, 4}, free_approach, anchor_node),
                   mesh.jump(free_approach, sink, anchor_node, alternate_dst)};
    mesh.ground(expected, sink, alternate_dst, input_local, shared_joint);
    mesh.jump(free_approach, sink, anchor_node, refused_dst, 1);
    mesh.arc(sink, CB_NODE_DST, refused_dst, CB_NODE_JOINT, refused_joint);
    mesh.arc(sink, CB_NODE_JOINT, refused_joint, CB_NODE_LOCAL, input_local);
    mesh.arc(sink, CB_NODE_DST, refused_dst, CB_NODE_LOCAL, blocked_local);
    mesh.jump(free_approach, sink, anchor_node, combined_dst, 2);
    mesh.arc(sink, CB_NODE_DST, combined_dst, CB_NODE_JOINT, extra_joint);
    mesh.arc(sink, CB_NODE_JOINT, extra_joint, CB_NODE_JOINT, shared_joint);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    pnr::RouteDesign::MovingConnectionFailure parent;
    std::string reason;
    const bool complete = router.routeWithDriverMoving(request, nullptr, &reason, nullptr,
                                                       nullptr, nullptr, &parent);
    require(complete, reason);
    // Count refused single-endpoint replacements before the succeeding Landing.
    // Called by count_if() for each recorded Moving decision.
    const auto refused = std::ranges::count_if(router.failure_decisions, [](const auto &entry)
    {
        return entry.contains("TRUNK_LEASE_REJECT phase=replacement_proof") &&
               entry.contains("occupied_landing=true occupied_takeoff=false");
    });
    require(refused == 1, "the fixture did not reject exactly one Landing replacement");
    require(request.from->coord == driver && request.to->coord == sink,
            "the driver or sink moved away from the intended route");
    require(router.route_stats.preempt_success == 1,
            "the fixed retrace displaced multiple owners before checking the single-owner path");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(first_owner.task), first_owner.original);
    expectPath(mesh.route(landing_owner), bypass);
    expectPath(mesh.route(blocked_owner), blocked);
    expectPath(mesh.route(extra_owner), extra);
    mesh.audit();
}

// Compare the two-JUMP placement and a held input that needs a longer occupied Landing route.
// Called by case856().
static void checkOccupiedLandingPlacements(bool held_input)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(12, 12);
    constexpr Coord original_driver{8, 1}, approach{4, 9}, sink{5, 9};
    const Coord new_driver = held_input ? Coord{4, 6} : Coord{4, 8};
    constexpr Coord incumbent_driver{3, 9};
    constexpr std::array corridor{Coord{7, 2}, Coord{7, 3}, Coord{7, 4}, Coord{7, 5},
        Coord{7, 6}, Coord{7, 7}, Coord{7, 8}, Coord{6, 8}, Coord{6, 9}};
    constexpr int decoy_arrival = 27, short_arrival = 68, shared_joint = 63;
    constexpr int incumbent_arrival = 69;
    constexpr int lanes = 8, first_lane_dst = 80;
    auto task = connection(mesh, original_driver, sink);
    task.to->outline.fixed = true;
    mesh.packable(new_driver);

    for (size_t i = 1; i < corridor.size(); ++i)
        for (int previous = 0; previous < lanes; ++previous)
            for (int lane = 0; lane < lanes; ++lane)
                mesh.jump(corridor[i - 1], corridor[i], first_lane_dst + previous, first_lane_dst + lane, lane);
    for (int lane = 0; lane < lanes; ++lane)
        mesh.jump(corridor.back(), sink, first_lane_dst + lane, decoy_arrival);
    mesh.arc(sink, CB_NODE_DST, decoy_arrival, CB_NODE_JOINT, shared_joint);

    Route requested{mesh.pin(new_driver, output_local, true)};
    if (held_input)
    {
        requested.push_back(mesh.jump(new_driver, {4, 7}, output_local, anchor_node, 0, true));
        requested.push_back(mesh.jump({4, 7}, {4, 8}, anchor_node));
        requested.push_back(mesh.jump({4, 8}, approach, anchor_node));
    }
    else
        requested.push_back(mesh.jump(new_driver, approach, output_local, anchor_node, 0, true));
    requested.push_back(mesh.jump(approach, sink, anchor_node, short_arrival));
    mesh.ground(requested, sink, short_arrival, input_local, shared_joint);

    auto &driver = mesh.cell(incumbent_driver, "occupying_driver", {{"O", true}});
    auto &load = mesh.cell(sink, "occupied_input", {{"I1", false}}, false);
    auto &net = mesh.net(driver, "O", load, "I1", "occupying_net");
    const auto incumbent = mesh.task(net, driver, load, "I1");
    Route original{mesh.pin(incumbent_driver, output_local, true),
                   mesh.jump(incumbent_driver, sink, output_local, incumbent_arrival, 0, true)};
    mesh.ground(original, sink, incumbent_arrival, secondary_local, shared_joint);
    Route bypass{original[0], original[1]};
    mesh.ground(bypass, sink, incumbent_arrival, secondary_local);
    mesh.store(incumbent, original);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    pnr::RouteDesign::MovingConnectionFailure parent;
    if (held_input)
    {
        router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
        router.moving_input_cells.insert(task.to);
    }
    const auto before = work(Engine::moving_trunk);
    std::string reason;
    require(router.routeWithDriverMoving(task, nullptr, &reason, nullptr, nullptr, nullptr,
                                        held_input ? &parent : nullptr), reason);
    const auto expanded = work(Engine::moving_trunk) - before;
    const size_t allowance = held_input ? full_search_states_per_hop + 400 : 64;
    require(expanded < allowance,
            "Moving used " + std::to_string(expanded) + " reverse states to select and validate the driver");
    require(task.from->coord == new_driver && task.to->coord == sink,
            "Moving bypassed the expected driver placement or moved the sink");
    expectPath(mesh.route(task), requested);
    expectPath(mesh.route(incumbent), bypass);
    require(router.route_stats.preempt_success == 1 && router.pending_route_todo.empty(),
            "Moving left an open incumbent or deferred work");
    mesh.audit();
}

// Find the eight-JUMP Takeoff through a second occupied Landing before opening the deep dead corridor.
// Called by case856().
static void checkHeldFanoutOccupiedLandingDepth()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord old_driver{1, 1}, new_driver{1, 9}, target{8, 8}, owner_driver{9, 8};
    constexpr int early_dst = 27, reachable_dst = 68, joint = 63;
    auto request = connection(mesh, old_driver, target);
    request.fanout = true;
    request.to->outline.fixed = true;
    mesh.packable(new_driver);

    constexpr std::array dead_corridor{Coord{0, 0}, Coord{0, 1}, Coord{0, 2},
        Coord{1, 2}, Coord{2, 1}, Coord{2, 2}, Coord{3, 2}, Coord{3, 3}};
    constexpr std::array dead_approach{Coord{3, 3}, Coord{4, 3}, Coord{4, 4}, Coord{5, 4},
        Coord{5, 5}, Coord{6, 5}, Coord{6, 6}, Coord{7, 6}, Coord{7, 7}};
    constexpr int first_lane = 92, lanes = 14;
    for (size_t i = 1; i < dead_corridor.size(); ++i)
        for (int lane = 0; lane < lanes; ++lane)
        {
            const auto edge = mesh.jump(dead_corridor[i - 1], dead_corridor[i], first_lane,
                                        first_lane + lane, lane);
            for (int previous = 1; previous < lanes; ++previous)
                mesh.arc(edge.from, CB_NODE_DST, first_lane + previous, CB_NODE_SRC, edge.jump);
        }
    for (size_t i = 1; i < dead_approach.size(); ++i)
        mesh.jump(dead_approach[i - 1], dead_approach[i], first_lane, first_lane);
    mesh.jump(dead_approach.back(), target, first_lane, early_dst, 0);
    mesh.jump(dead_approach.back(), target, first_lane, reachable_dst, 1);
    mesh.arc(target, CB_NODE_DST, early_dst, CB_NODE_JOINT, joint);
    mesh.arc(target, CB_NODE_DST, reachable_dst, CB_NODE_JOINT, joint);

    Route expected{mesh.pin(new_driver, output_local, true),
        mesh.jump(new_driver, {2, 9}, output_local, anchor_node, 0, true)};
    for (int x = 2; x < 8; ++x)
        expected.push_back(mesh.jump({x, 9}, {x + 1, 9}, anchor_node));
    expected.push_back(mesh.jump({8, 9}, target, anchor_node, reachable_dst));
    mesh.ground(expected, target, reachable_dst, input_local, joint);

    auto &owner_cell = mesh.cell(owner_driver, "joint_owner", {{"O", true}});
    auto &owner_sink = mesh.cell(target, "joint_sink", {{"I1", false}});
    auto &owner_net = mesh.net(owner_cell, "O", owner_sink, "I1", "joint_owner");
    const auto owner = mesh.task(owner_net, owner_cell, owner_sink, "I1");
    Route original{mesh.pin(owner_driver, output_local, true),
        mesh.jump(owner_driver, target, output_local, 75, 0, true)};
    mesh.ground(original, target, 75, secondary_local, joint);
    Route bypass{original[0], original[1]};
    mesh.ground(bypass, target, 75, secondary_local);
    mesh.finalize();
    mesh.store(owner, original);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    pnr::RouteDesign::MovingConnectionFailure enclosing_move;
    const auto before = work(Engine::moving_trunk);
    std::string reason;
    require(router.routeWithDriverMoving(request, nullptr, &reason, nullptr, nullptr, nullptr,
                                        &enclosing_move), reason);
    const auto states = work(Engine::moving_trunk) - before;
    require(states < full_search_states_per_hop + 400,
            "The occupied Fanout Landing used " + std::to_string(states) + " backward states");
    require(request.from->coord == new_driver && request.to->coord == target,
            "The occupied Fanout Landing must keep the sink in place");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(owner), bypass);
    require(router.route_stats.preempt_success == 1, "The owner must receive its single proved bypass");
    mesh.audit();
}


// Try a later occupied Landing before deepening a disconnected entry at the placed driver.
// Called by case856() for the wider placed-driver proof.
static void checkLaterOccupiedLandingFromPlacedDriver()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord driver{1, 1}, sink{8, 1}, victim_driver{9, 1};
    constexpr int first_dst = 27, usable_dst = 68, joint = 63;
    constexpr int victim_dst = 69;
    constexpr int lanes = 8, lane_dst = 80;
    const std::array decoys{Coord{7, 5}, Coord{8, 5}, Coord{8, 4},
                            Coord{7, 4}, Coord{7, 3}, Coord{8, 3}, Coord{8, 2}};
    auto task = connection(mesh, driver, sink);

    // Make the placed-driver proof use its existing wider corridor.
    mesh.jump(driver, {2, 7}, output_local, anchor_node, 0, true);
    mesh.jump({2, 7}, {2, 8}, anchor_node, 51);
    mesh.arc({2, 8}, CB_NODE_DST, 51, CB_NODE_LOCAL, 45);
    for (size_t i = 1; i < decoys.size(); ++i)
        for (int previous = 0; previous < lanes; ++previous)
            for (int lane = 0; lane < lanes; ++lane)
                mesh.jump(decoys[i - 1], decoys[i], lane_dst + previous, lane_dst + lane, lane);
    for (int lane = 0; lane < lanes; ++lane)
        mesh.jump(decoys.back(), sink, lane_dst + lane, first_dst);
    mesh.arc(sink, CB_NODE_DST, first_dst, CB_NODE_JOINT, joint);

    Route expected{mesh.pin(driver, output_local, true),
                   mesh.jump(driver, {2, 2}, output_local, anchor_node, 0, true),
                   mesh.jump({2, 2}, {4, 2}, anchor_node),
                   mesh.jump({4, 2}, {6, 2}, anchor_node),
                   mesh.jump({6, 2}, sink, anchor_node, usable_dst)};
    mesh.ground(expected, sink, usable_dst, input_local, joint);

    auto &occupant = mesh.cell(victim_driver, "occupied_driver", {{"O", true}});
    auto &load = mesh.cell(sink, "occupied_receiver", {{"I1", false}});
    auto &net = mesh.net(occupant, "O", load, "I1", "occupied_input");
    const auto owner = mesh.task(net, occupant, load, "I1");
    Route original{mesh.pin(victim_driver, output_local, true),
                   mesh.jump(victim_driver, sink, output_local, victim_dst, 0, true)};
    mesh.ground(original, sink, victim_dst, secondary_local, joint);
    Route bypass{original[0], original[1]};
    mesh.ground(bypass, sink, victim_dst, secondary_local);
    mesh.store(owner, original);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(task.to);
    pnr::RouteDesign::MovingConnectionFailure parent;
    std::string reason;
    const auto before = work(Engine::moving_trunk);
    require(router.routeWithDriverMoving(task, nullptr, &reason, nullptr, nullptr, nullptr, &parent), reason);
    const auto expanded = work(Engine::moving_trunk) - before;
    require(expanded <= full_search_states_per_hop,
            "the disconnected first Landing consumed the placed driver's work: " + std::to_string(expanded));
    require(task.from->coord == driver && router.route_stats.preempt_success == 1,
            "the placed driver did not prove and preempt the occupied Landing");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(owner), bypass);
    mesh.audit();
}


// Check that a driver can avoid the occupied Takeoff of a refused two-endpoint route.
// Called by case856().
static void checkFreeTakeoffDetour()
{
    using namespace fpga;
    Mesh mesh(10, 30);
    constexpr Coord old_driver{8, 3}, driver{2, 3}, relay{5, 3}, sink{7, 3}, other{7, 2};
    constexpr int refused_dst = 35, refused_joint = 64;
    auto task = connection(mesh, old_driver, sink);
    task.to->outline.fixed = true;
    mesh.packable(driver);
    auto &sender = mesh.cell(other, "blocked_owner", {{"O", true}});
    auto &receiver = mesh.cell(sink, "blocked_receiver", {{"I1", false}});
    auto &net = mesh.net(sender, "O", receiver, "I1", "blocked_owner");
    const auto blocked_owner = mesh.task(net, sender, receiver, "I1");
    Route blocked{mesh.pin(other, output_local, true), mesh.jump(other, sink, output_local, 77, 0, true)};
    mesh.ground(blocked, sink, 77, secondary_local, refused_joint);
    mesh.store(blocked_owner, blocked);
    constexpr Coord upstream{1, 3}, shared{4, 3}, downstream{4, 5};
    auto &source = mesh.cell(upstream, "upstream", {{"O", true}});
    auto &load = mesh.cell(downstream, "downstream", {{"I0", false}});
    auto &crossing = mesh.net(source, "O", load, "I0", "crossing");
    const auto takeoff_owner = mesh.task(crossing, source, load);
    const auto crossing_path = mesh.line({upstream, driver, shared, downstream});
    mesh.store(takeoff_owner, crossing_path);
    mesh.jump(driver, shared, output_local, anchor_node, 0, true);
    mesh.jump(shared, sink, anchor_node, refused_dst);
    mesh.arc(sink, CB_NODE_DST, refused_dst, CB_NODE_JOINT, refused_joint);
    mesh.arc(sink, CB_NODE_JOINT, refused_joint, CB_NODE_LOCAL, input_local);
    mesh.arc(sink, CB_NODE_DST, refused_dst, CB_NODE_LOCAL, secondary_local);

    constexpr int first_dst = 17, first_joint = 62, first_local = 22;
    constexpr Coord first_sender{8, 2};
    auto &first_source = mesh.cell(first_sender, "first_owner", {{"O", true}});
    auto &first_load = mesh.cell(sink, "first_receiver", {{"I1", false}}, false, "LUT6", 4);
    mesh.tile(sink).tile_type->pin_map.nodes[{"LUT6", "I1", 4}].setBit(first_local);
    auto &first_net = mesh.net(first_source, "O", first_load, "I1", "first_owner");
    auto first_task = mesh.task(first_net, first_source, first_load, "I1");
    Route first{mesh.pin(first_sender, output_local, true), mesh.jump(first_sender, sink, output_local, 76, 0, true)};
    mesh.ground(first, sink, 76, first_local, first_joint);
    mesh.store(first_task, first);
    mesh.jump(old_driver, sink, output_local, first_dst, 0, true);
    mesh.arc(sink, CB_NODE_DST, first_dst, CB_NODE_JOINT, first_joint);
    mesh.arc(sink, CB_NODE_JOINT, first_joint, CB_NODE_LOCAL, input_local);
    mesh.arc(sink, CB_NODE_DST, first_dst, CB_NODE_LOCAL, first_local);

    const auto expected = mesh.line({driver, {2, 9}, {2, 15}, {2, 21}, {2, 27},
                                     {5, 21}, {5, 15}, {5, 9}, relay, sink});
    const auto transit = occupyJump(mesh, expected[expected.size() - 3]);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    pnr::RouteDesign::MovingConnectionFailure parent;
    std::string reason;
    const bool complete = router.routeWithDriverMoving(task, nullptr, &reason, nullptr, nullptr, nullptr, &parent);
    require(complete, "free Takeoff detour failed. " + reason);
    require(task.from->coord == driver && task.to->coord == sink && router.route_stats.preempt_success == 1,
            "the fixed driver should displace only the owner of the last JUMP");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(transit.task), transit.bypass);
    expectPath(mesh.route(blocked_owner), blocked);
    expectPath(mesh.route(takeoff_owner), crossing_path);
    expectPath(mesh.route(first_task), first);
    mesh.audit();
}

// Test short occupied Landing and exact replacements for ordinary and held inputs.
// Called by runRoutingEngineRegression() for 8.56_moving_checks_short_occupied_landing_placements.
void case856()
{
    checkLaterOccupiedLandingFromPlacedDriver();
    checkOccupiedLandingPlacements(false);
    checkOccupiedLandingPlacements(true);
    checkFreeTakeoffToOccupiedLanding();
    checkFreeTakeoffDetour();
    checkHeldFanoutOccupiedLandingDepth();
}

} // namespace routing_engines
