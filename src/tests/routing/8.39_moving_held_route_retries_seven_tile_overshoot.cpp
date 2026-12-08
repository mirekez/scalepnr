#include "Mesh.h"

namespace routing_engines
{
namespace
{

void checkRouteOvershoot(int detour, bool expected, bool hold_driver = true, bool held_by_parent = false)
{
    Mesh mesh;
    constexpr Coord driver{8, 1}, sink{8, 8};
    auto task = connection(mesh, driver, sink);
    task.from->outline.fixed = hold_driver;
    task.to->outline.fixed = true;
    const int outer_x = driver.x - detour;
    const auto path = detour == 8
        ? mesh.line({driver, {2, 3}, {0, 4}, {0, 6}, {2, 7}, sink})
        : mesh.line({driver, {outer_x, 3}, {outer_x, 5}, {outer_x, 7}, {outer_x, 8}, sink});
    if (detour == 5)
        mesh.line({driver, {1, 5}, sink}, output_local, input_local, 1);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    router.route_preemption_enabled = true;
    const auto driver_pos = task.from->pos;
    const auto sink_pos = task.to->pos;
    std::string reason;
    pnr::RouteDesign::MovingConnectionFailure parent;
    const bool complete = router.routeWithDriverMoving(
        task, nullptr, &reason, nullptr, nullptr, nullptr, held_by_parent ? &parent : nullptr,
        hold_driver && !held_by_parent);
    require(complete == expected && router.routeTaskIsComplete(task) == expected,
            std::format("route with {} Tiles of overshoot, hold_driver={} and held_by_parent={} returned {}: {}",
                        detour, hold_driver, held_by_parent, complete, reason));
    if (expected)
        expectPath(mesh.route(task), path);
    require(task.from->coord == driver && task.to->coord == sink &&
                task.from->pos == driver_pos && task.to->pos == sink_pos &&
                router.pending_route_todo.empty(),
            "routing moved a placed endpoint or deferred the connection");
    mesh.audit();
}
// Check that a lateral detour routes at the existing sites and owns each JUMP.
// Called by case839() for explicit holds, a parent hold and a relocatable driver.

void checkFreeDetourBeforeOccupiedTakeoff()
{
    Mesh mesh;
    constexpr Coord driver{8, 1}, sink{8, 8};
    auto task = connection(mesh, driver, sink);
    task.from->outline.fixed = task.to->outline.fixed = true;
    const auto narrow = mesh.line({driver, {8, 3}, {8, 6}, sink});
    const auto detour = mesh.line({driver, {1, 3}, {1, 5}, {1, 7}, {1, 8}, sink},
                                  output_local, input_local, 1);
    const auto incumbent = occupyJump(mesh, narrow[1]);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    router.route_preemption_enabled = true;
    std::string reason;
    require(router.routeWithDriverMoving(task, nullptr, &reason, nullptr, nullptr, nullptr,
                                        nullptr, /*fixed_endpoints=*/true), reason);
    require(router.route_stats.preempt_success == 0,
            "Moving tried the occupied Takeoff before the free seven-Tile detour");
    expectPath(mesh.route(task), detour);
    expectPath(mesh.route(incumbent.task), incumbent.original);
    require(task.from->coord == driver && task.to->coord == sink &&
                router.pending_route_todo.empty(),
            "the free retry moved a held endpoint or deferred routing");
    mesh.audit();
}
// Finish a held connection through the free seven-Tile detour before disturbing an incumbent.
// Called by case839() with a replaceable owner on the ordinary Takeoff.

void checkHeldTakeoffBeforeDeepGrounding(bool detour_after_takeoff, bool movable_sink)
{
    Mesh mesh(24, 19);
    constexpr Coord driver{16, 2}, sink{16, 12};
    constexpr int decoy_base = 100, lanes = 8;
    auto task = connection(mesh, driver, sink);
    task.from->outline.fixed = true;
    task.to->outline.fixed = !movable_sink;
    const auto detour = detour_after_takeoff
        ? mesh.line({driver, {15, 4}, {9, 5}, {9, 8}, sink})
        : mesh.line({driver, {9, 5}, {9, 8}, sink});

    for (int lane = 0; lane < lanes; ++lane)
        mesh.jump({16, 13}, sink, decoy_base + lane, landing_node, lane);
    for (int y = 14; y <= 17; ++y)
        for (int from = 0; from < lanes; ++from)
            for (int to = 0; to < lanes; ++to)
                mesh.jump({16, y}, {16, y - 1}, decoy_base + from, decoy_base + to, to);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    router.route_preemption_enabled = true;
    const auto backward_before = work(Engine::moving_trunk);
    std::string reason;
    const bool complete = router.routeWithDriverMoving(task, nullptr, &reason,
        nullptr, nullptr, nullptr, nullptr, /*fixed_endpoints=*/!movable_sink);
    const auto expanded = work(Engine::moving_trunk) - backward_before;
    require(complete, std::format("held Takeoff failed after {} backward states: {}", expanded, reason));
    require(expanded <= pnr::route_detail::full_search_states_per_hop + 20,
            std::format("held Takeoff waited for {} backward states in disconnected Grounding", expanded));
    expectPath(mesh.route(task), detour);
    require(task.from->coord == driver && task.to->coord == sink && router.pending_route_todo.empty(),
            "the held Takeoff moved an endpoint or deferred the connection");
    mesh.audit();
}
// Give a seven-Tile route a turn before disconnected Grounding spends the scan allowance.
// Called by case839() with overshoot at Takeoff or a later JUMP, including a movable sink.
// Each unrelated lane creates a separate backward continuation inside the ordinary bounds.

void checkOccupiedGroundingDetour()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{8, 1}, sink{8, 8}, outer_start{1, 3}, outer_end{1, 8};
    constexpr Coord owner_driver{8, 5}, owner_load{9, 9};
    constexpr int terminal = 71, owner_arrival = 72, owner_input = 73, joint = 60;
    auto task = connection(mesh, driver, sink);
    task.from->outline.fixed = task.to->outline.fixed = true;
    Route expected{mesh.pin(driver, output_local, true),
                   mesh.jump(driver, outer_start, output_local, terminal, 0, true),
                   mesh.jump(outer_start, outer_end, terminal, terminal),
                   mesh.jump(outer_end, sink, terminal, terminal)};
    mesh.ground(expected, sink, terminal, input_local, joint);

    auto &owner = mesh.cell(owner_driver, "owner", {{"O", true}});
    auto &load = mesh.cell(owner_load, "owner_load", {{"I0", false}});
    auto incumbent = mesh.task(mesh.net(owner, "O", load, "I0", "occupied_grounding"), owner, load);
    Route existing{mesh.pin(owner_driver, output_local, true),
                   mesh.jump(owner_driver, sink, output_local, owner_arrival, 7, true),
                   mesh.jump(sink, owner_load, owner_arrival, owner_input, 7, false, joint)};
    mesh.ground(existing, owner_load, owner_input);
    Route bypass{existing[0], existing[1],
                 mesh.jump(sink, owner_load, owner_arrival, owner_input, 8)};
    mesh.ground(bypass, owner_load, owner_input);
    mesh.finalize();
    mesh.store(incumbent, existing);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    std::string reason;
    const bool connected = router.routeWithDriverMoving(task, nullptr, &reason, nullptr, nullptr,
                                                         nullptr, nullptr, /*fixed_endpoints=*/true);
    require(connected, "occupied Grounding missed the fixed seven-Tile detour: " + reason);
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(incumbent), bypass);
    require(router.route_stats.preempt_success == 1 && router.pending_route_todo.empty(),
            "the occupied Grounding did not keep the incumbent's Takeoff and complete its bypass");
    mesh.audit();
}
// Reach occupied Grounding through a seven-Tile detour and prove its owner's bypass.
// Called by case839() after the corresponding free detour checks.

void checkOccupiedGroundingJumpDetour()
{
    Mesh mesh;
    constexpr Coord driver{8, 1}, sink{8, 8};
    auto task = connection(mesh, driver, sink);
    task.from->outline.fixed = task.to->outline.fixed = true;
    const auto expected = mesh.line({driver, {1, 3}, {1, 8}, sink});
    const auto incumbent = occupyJump(mesh, expected[3]);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    std::string reason;
    const bool connected = router.routeWithDriverMoving(task, nullptr, &reason, nullptr, nullptr, nullptr,
                                                         nullptr, /*fixed_endpoints=*/true);
    require(connected, "occupied Grounding missed the paired SRC and DST at seven Tiles: " + reason);
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(incumbent.task), incumbent.bypass);
    require(router.route_stats.preempt_success == 1 && router.pending_route_todo.empty(),
            "taking the transit JUMP left its incumbent unfinished");
    mesh.audit();
}
// Claim both ends of a transit JUMP on a seven-Tile Grounding and reconnect its owner.
// Called by case839() after the occupied JOINT fixture.

} // namespace

void case839()
{
    checkRouteOvershoot(5, true);
    checkRouteOvershoot(7, true);
    checkRouteOvershoot(8, false);
    checkFreeDetourBeforeOccupiedTakeoff();
    checkHeldTakeoffBeforeDeepGrounding(/*detour_after_takeoff=*/false, /*movable_sink=*/false);
    checkHeldTakeoffBeforeDeepGrounding(/*detour_after_takeoff=*/true, /*movable_sink=*/false);
    checkHeldTakeoffBeforeDeepGrounding(/*detour_after_takeoff=*/true, /*movable_sink=*/true);
    checkOccupiedGroundingDetour();
    checkOccupiedGroundingJumpDetour();
    checkRouteOvershoot(5, true, false);
    checkRouteOvershoot(7, true, false);
    checkRouteOvershoot(7, true, true, true);
}
// Check the seven-Tile retry and its priority over occupied Takeoff.
// Called by runRoutingEngineRegression() for 8.39_moving_held_route_retries_seven_tile_overshoot.

} // namespace routing_engines
