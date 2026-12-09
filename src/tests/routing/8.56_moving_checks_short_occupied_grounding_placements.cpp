#include "Mesh.h"

#include <algorithm>
#include <array>

namespace routing_engines
{

static void checkFreeTakeoffToOccupiedGrounding()
{
    using namespace fpga;
    Mesh mesh(10, 10);
    constexpr Coord old_driver{8, 3}, driver{2, 3}, occupied_approach{7, 3}, free_approach{7, 4}, sink{9, 3};
    constexpr Coord grounding_driver{8, 2}, blocked_driver{9, 2}, extra_driver{9, 4};
    constexpr int occupied_dst = 16, alternate_dst = 48, shared_joint = 63;
    constexpr int refused_dst = 35, refused_joint = 64, blocked_local = 22;
    constexpr int combined_dst = 42, extra_joint = 65, extra_local = 23;
    auto request = connection(mesh, old_driver, sink);
    request.to->outline.fixed = true;
    mesh.packable(driver);
    const auto contested = mesh.jump(driver, occupied_approach, output_local, landing_node, 0, true);
    const auto first_owner = occupyJump(mesh, contested);

    auto &sender = mesh.cell(grounding_driver, "grounding_owner", {{"O", true}});
    auto &receiver = mesh.cell(sink, "grounding_receiver", {{"I1", false}});
    auto &net = mesh.net(sender, "O", receiver, "I1", "grounding_owner");
    const auto grounding_owner = mesh.task(net, sender, receiver, "I1");
    Route original{mesh.pin(grounding_driver, output_local, true),
                   mesh.jump(grounding_driver, sink, output_local, 75, 0, true)};
    mesh.ground(original, sink, 75, secondary_local, shared_joint);
    Route bypass{original.front(), mesh.jump(grounding_driver, sink, output_local, 76, 1, true)};
    mesh.ground(bypass, sink, 76, secondary_local);
    mesh.store(grounding_owner, original);

    auto &blocked_sender = mesh.cell(blocked_driver, "blocked_owner", {{"O", true}});
    auto &blocked_receiver = mesh.cell(sink, "blocked_receiver", {{"I1", false}}, false, "LUT6", 4);
    mesh.tile(sink).tile_type->pin_map.nodes[{"LUT6", "I1", 4}].setBit(blocked_local);
    auto &blocked_net = mesh.net(blocked_sender, "O", blocked_receiver, "I1", "blocked_owner");
    const auto blocked_owner = mesh.task(blocked_net, blocked_sender, blocked_receiver, "I1");
    Route blocked{mesh.pin(blocked_driver, output_local, true),
                  mesh.jump(blocked_driver, sink, output_local, 77, 0, true)};
    mesh.ground(blocked, sink, 77, blocked_local, refused_joint);
    mesh.store(blocked_owner, blocked);

    auto &extra_sender = mesh.cell(extra_driver, "extra_grounding_owner", {{"O", true}});
    auto &extra_receiver = mesh.cell(sink, "extra_grounding_sink", {{"I2", false}});
    mesh.tile(sink).tile_type->pin_map.nodes[{"LUT6", "I2", 3}].setBit(extra_local);
    auto &extra_net = mesh.net(extra_sender, "O", extra_receiver, "I2", "extra_grounding_owner");
    const auto extra_owner = mesh.task(extra_net, extra_sender, extra_receiver, "I2");
    Route extra{mesh.pin(extra_driver, output_local, true),
                mesh.jump(extra_driver, sink, output_local, 78, 0, true)};
    mesh.ground(extra, sink, 78, extra_local, extra_joint);
    Route extra_bypass{extra.front(), mesh.jump(extra_driver, sink, output_local, 79, 1, true)};
    mesh.ground(extra_bypass, sink, 79, extra_local);
    mesh.store(extra_owner, extra);

    mesh.jump(occupied_approach, sink, landing_node, occupied_dst);
    mesh.arc(sink, CB_NODE_DST, occupied_dst, CB_NODE_JOINT, shared_joint);
    Route expected{mesh.pin(driver, output_local, true),
                   mesh.jump(driver, {2, 4}, output_local, landing_node, 0, true),
                   mesh.jump({2, 4}, {5, 4}, landing_node),
                   mesh.jump({5, 4}, free_approach, landing_node),
                   mesh.jump(free_approach, sink, landing_node, alternate_dst)};
    mesh.ground(expected, sink, alternate_dst, input_local, shared_joint);
    mesh.jump(free_approach, sink, landing_node, refused_dst, 1);
    mesh.arc(sink, CB_NODE_DST, refused_dst, CB_NODE_JOINT, refused_joint);
    mesh.arc(sink, CB_NODE_JOINT, refused_joint, CB_NODE_LOCAL, input_local);
    mesh.arc(sink, CB_NODE_DST, refused_dst, CB_NODE_LOCAL, blocked_local);
    mesh.jump(free_approach, sink, landing_node, combined_dst, 2);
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
    const auto refused = std::ranges::count_if(router.failure_decisions, [](const auto &entry)
    {
        return entry.contains("TRUNK_LEASE_REJECT phase=replacement_proof") &&
               entry.contains("occupied_grounding=true occupied_takeoff=false");
    });
    // Count refused single-endpoint replacements before the succeeding Grounding.
    // Called by count_if() for each recorded Moving decision.
    require(refused == 1, "the fixture did not reject exactly one Grounding replacement");
    require(request.from->coord == driver && request.to->coord == sink,
            "the driver or sink moved away from the intended route");
    require(router.route_stats.preempt_success == 1,
            "the fixed retrace displaced multiple owners before checking the single-owner path");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(first_owner.task), first_owner.original);
    expectPath(mesh.route(grounding_owner), bypass);
    expectPath(mesh.route(blocked_owner), blocked);
    expectPath(mesh.route(extra_owner), extra);
    mesh.audit();
}
// Check that a fixed retrace tries another single occupied Grounding after a refused replacement.
// Called by case856().

static void checkOccupiedGroundingPlacements(bool held_input)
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
    constexpr int incumbent_arrival = 69, incumbent_bypass = 71;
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
        requested.push_back(mesh.jump(new_driver, {4, 7}, output_local, landing_node, 0, true));
        requested.push_back(mesh.jump({4, 7}, {4, 8}, landing_node));
        requested.push_back(mesh.jump({4, 8}, approach, landing_node));
    }
    else
        requested.push_back(mesh.jump(new_driver, approach, output_local, landing_node, 0, true));
    requested.push_back(mesh.jump(approach, sink, landing_node, short_arrival));
    mesh.ground(requested, sink, short_arrival, input_local, shared_joint);

    auto &driver = mesh.cell(incumbent_driver, "occupying_driver", {{"O", true}});
    auto &load = mesh.cell(sink, "occupied_input", {{"I1", false}}, false);
    auto &net = mesh.net(driver, "O", load, "I1", "occupying_net");
    const auto incumbent = mesh.task(net, driver, load, "I1");
    Route original{mesh.pin(incumbent_driver, output_local, true),
                   mesh.jump(incumbent_driver, sink, output_local, incumbent_arrival, 0, true)};
    mesh.ground(original, sink, incumbent_arrival, secondary_local, shared_joint);
    Route bypass{original.front(),
                 mesh.jump(incumbent_driver, sink, output_local, incumbent_bypass, 1, true)};
    mesh.ground(bypass, sink, incumbent_bypass, secondary_local);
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
// Compare the two-JUMP placement and a held input that needs a longer occupied Grounding route.
// Called by case856().

void case856()
{
    checkOccupiedGroundingPlacements(false);
    checkOccupiedGroundingPlacements(true);
    checkFreeTakeoffToOccupiedGrounding();
}
// Test that an occupied Grounding with a short Takeoff can beat a dead corridor.
// Called by runRoutingEngineRegression() for 8.56_moving_checks_short_occupied_grounding_placements.

} // namespace routing_engines
