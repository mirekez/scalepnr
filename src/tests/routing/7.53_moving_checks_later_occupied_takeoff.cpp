#include "Mesh.h"

namespace routing_engines
{
namespace
{

Transit occupyTakeoff(Mesh &mesh, const Wire &takeoff, Coord upstream, Coord load,
                      int owner_entry, std::string_view name, bool can_replace = true)
{
    auto &driver = mesh.cell(upstream, std::string(name) + "_driver", {{"O", true}});
    auto &sink = mesh.cell(load, std::string(name) + "_sink", {{"I0", false}});
    auto &net = mesh.net(driver, "O", sink, "I0", name);
    auto task = mesh.task(net, driver, sink);
    constexpr int input_dst = 153;
    Route original{mesh.pin(upstream, output_local, true),
                   mesh.jump(upstream, takeoff.from, output_local, owner_entry, 7, true),
                   mesh.jump(takeoff.from, takeoff.to, owner_entry, takeoff.dst,
                             takeoff.jump & 15),
                   mesh.jump(takeoff.to, load, takeoff.dst, input_dst, 7)};
    mesh.ground(original, load, input_dst);
    Route bypass;
    if (can_replace)
    {
        bypass = {original[0], original[1],
                  mesh.jump(takeoff.from, load, owner_entry, input_dst, 8)};
        mesh.ground(bypass, load, input_dst);
    }
    const size_t binding = mesh.store(task, original);
    return {std::move(task), std::move(original), std::move(bypass), binding};
}
// Install the occupied physical Takeoff and, when available, a bypass from its owner's retained DST.
// Called by case753() and its placement, bounds and replacement fixtures.

void checkPlacementAfterOccupiedTakeoff()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{0, 1}, old_sink{9, 2}, first{1, 1}, later{0, 2}, selected{0, 4};
    constexpr int decoy = 90, good = 55, lanes = 6;
    auto task = connection(mesh, source, old_sink);
    task.from->outline.fixed = true;
    mesh.packable(selected);
    const auto dead_takeoff = mesh.jump(source, first, output_local, decoy, 0, true);
    const auto useful_takeoff = mesh.jump(source, later, output_local, good, 0, true);
    const auto dead_owner = occupyTakeoff(mesh, dead_takeoff, {0, 0}, {2, 0}, 70, "placement_dead");
    const auto useful_owner = occupyTakeoff(mesh, useful_takeoff, {1, 0}, {0, 3}, 71, "placement_live");

    for (int x = first.x; x < 9; ++x)
        for (int entry = 0; entry < lanes; ++entry)
            for (int lane = 0; lane < lanes; ++lane)
                mesh.jump({x, 1}, {x + 1, 1}, decoy + entry, decoy + lane, lane);
    for (int lane = 0; lane < lanes; ++lane)
        mesh.arc({9, 1}, CB_NODE_DST, decoy + lane, CB_NODE_LOCAL, 181 + lane);

    Route expected{mesh.pin(source, output_local, true), useful_takeoff,
                   mesh.jump(later, selected, good, good)};
    mesh.ground(expected, selected, good);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    const auto before = work(Engine::moving_destination);
    std::string reason;
    const bool moved = router.moveSinkAndReconnect(task, nullptr, &task, &reason);
    require(moved, reason);
    require(task.to->coord == selected && router.routeTaskIsComplete(task),
            "the later occupied anchor did not reach the packable sink");
    require(work(Engine::moving_destination) - before <
                3 * pnr::route_detail::full_search_states_per_hop,
            "sink placement repeated expensive occupied anchor work");
    require(router.route_stats.preempt_success == 1 && router.pending_route_todo.empty(),
            "the accepted cut did not finish the incumbent's replacement in the same call");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(dead_owner.task), dead_owner.original);
    expectPath(mesh.route(useful_owner.task), useful_owner.bypass);
    mesh.audit();
}
// Move the sink past a later occupied Takeoff after one anchor's bounded proof fails.
// Called by case753() before the fixed-endpoint proof.
// Six physical lanes per Tile create more suffix states than one anchor can spend.

void checkFixedSinkAfterRefusedPath()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{1, 4}, departure{3, 4}, shared{5, 4}, detour{4, 6};
    constexpr Coord destination{7, 4}, load{5, 2};
    auto task = connection(mesh, driver, {9, 4});
    task.from->outline.fixed = true;
    mesh.packable(destination);
    const auto takeoff = mesh.jump(driver, departure, output_local, 55, 0, true);
    auto owner = occupyTakeoff(mesh, takeoff, {1, 2}, load, 70, "owner", false);
    const auto contested = mesh.jump(departure, shared, 55, 60);
    mesh.jump(shared, destination, 60, 61);
    mesh.arc(destination, CB_NODE_DST, 61, CB_NODE_LOCAL, input_local);

    // The incumbent can avoid the contested Takeoff only by using the straight path.
    owner.bypass = {owner.original[0], owner.original[1],
                    mesh.jump(driver, departure, 70, 56, 1),
                    mesh.jump(departure, shared, 56, 60, contested.jump & 15),
                    mesh.jump(shared, load, 60, 153, 8)};
    mesh.ground(owner.bypass, load, 153);
    Route expected{mesh.pin(driver, output_local, true), takeoff,
                   mesh.jump(departure, detour, 55, 62), mesh.jump(detour, destination, 62, 63)};
    mesh.ground(expected, destination, 63);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    std::string reason;
    const bool moved = router.moveSinkAndReconnect(task, nullptr, &task, &reason);
    require(moved, "the fixed retrace missed the alternative after preemption failed: " + reason);
    require(task.to->coord == destination && router.routeTaskIsComplete(task) &&
            router.routeTaskIsComplete(owner.task), "both routes must finish at the chosen placement");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(owner.task), owner.bypass);
    mesh.audit();
}
// Keep the occupied Takeoff and change the next JUMP when the first path blocks its owner.
// Called by case753() for a fixed retrace with two paths to the same sink.

void checkUnreplaceableTakeoff()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{2, 4}, old_sink{8, 4}, first{4, 4}, later{6, 4};
    auto task = connection(mesh, source, old_sink);
    task.from->outline.fixed = true;
    mesh.packable(first);
    mesh.packable(later);
    const auto refused = mesh.jump(source, first, output_local, 90, 0, true);
    const auto usable = mesh.jump(source, later, output_local, 91, 0, true);
    const auto fixed_owner = occupyTakeoff(mesh, refused, {2, 2}, {4, 2}, 70, "cannot_replace", false);
    const auto movable_owner = occupyTakeoff(mesh, usable, {1, 6}, {6, 6}, 71, "can_replace");
    Route first_route{refused};
    mesh.ground(first_route, first, refused.dst);
    Route expected{mesh.pin(source, output_local, true), usable};
    mesh.ground(expected, later, usable.dst);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    std::string reason;
    const bool moved = router.moveSinkAndReconnect(task, nullptr, &task, &reason);
    require(moved, reason);
    require(task.to->coord == later && router.routeTaskIsComplete(task),
            "Moving did not try the next packable destination after a refused Takeoff");
    require(router.route_stats.preempt_success == 1 && router.pending_route_todo.empty(),
            "Moving did not complete the one eligible replacement in the same call");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(fixed_owner.task), fixed_owner.original);
    expectPath(mesh.route(movable_owner.task), movable_owner.bypass);
    mesh.audit();
}
// Try another sink placement when a complete transit owner cannot be replaced at the first Takeoff.
// Called by case753() after checking the occupied Takeoff suffix search.

void checkRepeatedReplacementProofs()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{0, 1}, old_sink{9, 2}, first{1, 1};
    constexpr int decoy = 90, lanes = 6;
    auto task = connection(mesh, source, old_sink);
    task.from->outline.fixed = true;
    const auto occupied_takeoff = mesh.jump(source, first, output_local, decoy, 0, true);
    const auto incumbent = occupyTakeoff(mesh, occupied_takeoff, {0, 0}, {2, 0}, 70, "occupied_takeoff", false);

    constexpr int bypass_parent = 196, owner_entry = 70, owner_transit = 197;
    mesh.jump(source, first, owner_entry, bypass_parent, 8);
    mesh.jump(first, {1, 2}, bypass_parent, owner_transit);
    mesh.jump({1, 2}, {2, 2}, owner_transit, owner_transit);
    mesh.jump({2, 2}, {3, 1}, owner_transit, owner_transit);
    mesh.jump(first, {2, 1}, decoy, decoy);
    mesh.jump({2, 1}, {3, 1}, decoy, decoy);
    const auto shared_jump = mesh.jump({3, 1}, {4, 1}, decoy, decoy);
    mesh.arc({3, 1}, CB_NODE_DST, owner_transit, CB_NODE_SRC, shared_jump.jump);
    mesh.jump({4, 1}, {4, 0}, decoy, owner_transit, 8);
    mesh.jump({4, 0}, {3, 0}, owner_transit, owner_transit, 8);
    mesh.jump({3, 0}, {2, 0}, owner_transit, 153, 8);
    for (int x = 4; x < 9; ++x)
        for (int entry = 0; entry < lanes; ++entry)
            for (int lane = 0; lane < lanes; ++lane)
                mesh.jump({x, 1}, {x + 1, 1}, decoy + entry, decoy + lane, lane);
    for (int x = 5; x <= 9; ++x)
    {
        mesh.packable({x, 1});
        for (int lane = 0; lane < lanes; ++lane)
            mesh.arc({x, 1}, CB_NODE_DST, decoy + lane, CB_NODE_LOCAL, input_local);
    }
    constexpr Coord dead_approach{3, 0}, owner_sink{2, 0};
    constexpr int dead_arrival = 154;
    const auto dead_exit = mesh.jump(dead_approach, owner_sink, output_local, dead_arrival, 0, true);
    mesh.arc(owner_sink, CB_NODE_DST, dead_arrival, CB_NODE_LOCAL, input_local);
    for (int joint = 100; joint < 3900; ++joint)
        mesh.arc(dead_approach, CB_NODE_JOINT, joint, CB_NODE_SRC, dead_exit.jump);

    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    const auto replacements = work(Engine::preemption_replacement);
    std::string reason;
    const bool moved = router.moveSinkAndReconnect(task, nullptr, &task, &reason);
    const auto replacement_work = work(Engine::preemption_replacement) - replacements;
    require(!moved && task.to->coord == old_sink && !router.routeTaskIsComplete(task),
            "Moving published a candidate whose incumbent could not be replaced");
    require(replacement_work > 0 &&
            replacement_work <= pnr::route_detail::moving_trace_budget,
            "Moving repeated the same costly Takeoff proof");
    require(router.pending_route_todo.empty() && router.route_stats.preempt_success == 0,
            "the refused Takeoff left deferred work or published a cut");
    expectPath(mesh.route(incumbent.task), incumbent.original);
    mesh.audit();
}

// Bound replacement work across proposed sink positions that use the same occupied Takeoff.
// Called by case753() alongside the occupied Takeoff placement and preservation cases.
// The mesh needs distinct JUMP lanes and candidate sites to repeat the failed replacement proof.

void checkOccupiedTakeoffPreviews()
{
    Mesh mesh;
    constexpr Coord source{0, 1}, old_sink{9, 2}, anchor{1, 1};
    auto task = connection(mesh, source, old_sink);
    task.from->outline.fixed = true;
    const auto takeoff = mesh.jump(source, anchor, output_local, 90, 0, true);
    const auto owner = occupyTakeoff(mesh, takeoff, {0, 0}, {2, 0}, 70, "incumbent", false);
    mesh.packable({4, 1});
    for (int lane = 0; lane < 14; ++lane)
    {
        mesh.jump(anchor, {2, 1}, 90, 90 + lane, lane);
        mesh.arc({2, 1}, fpga::CB_NODE_DST, 90 + lane, fpga::CB_NODE_LOCAL, 180 + lane);
        mesh.arc({0, 7}, fpga::CB_NODE_DST, 120 + lane, fpga::CB_NODE_LOCAL, 180 + lane);
        mesh.jump(source, {0, 2}, 70, 120 + lane, lane);
    }
    for (int y = 2; y < 7; ++y)
        for (int entry = 0; entry < 14; ++entry)
            for (int lane = 0; lane < 14; ++lane)
                mesh.jump({0, y}, {0, y + 1}, 120 + entry, 120 + lane, lane);
    mesh.finalize();
    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    const auto before = work(Engine::preemption_replacement);
    std::string reason;
    const bool moved = router.moveSinkAndReconnect(task, nullptr, &task, &reason);
    const auto states = work(Engine::preemption_replacement) - before;
    require(!moved && task.to->coord == old_sink && !router.routeTaskIsComplete(task),
            "a speculative Takeoff changed the sink");
    require(states > 0 && states <= 2 * pnr::route_detail::full_search_states_per_hop,
            "Moving renewed the replacement preview allowance at each exit: " + std::to_string(states));
    expectPath(mesh.route(owner.task), owner.original);
    mesh.audit();
}
// Bound speculative replacement work before any complete sink path exists.
// Called by case753() for an occupied Takeoff with fourteen possible onward JUMPs.
// Distinct physical JUMPs and owner alternatives require individual mesh connections.

} // namespace

void checkOccupiedPlacementBounds()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{2, 4}, old_sink{9, 4}, far_anchor{9, 3},
                    overshot_sink{3, 3}, near_anchor{2, 6}, selected{3, 7};
    constexpr int far_dst = 90, near_dst = 55;
    auto task = connection(mesh, source, old_sink);
    task.from->outline.fixed = true;
    mesh.packable(overshot_sink);
    mesh.packable(selected);
    const auto far = mesh.jump(source, far_anchor, output_local, far_dst, 0, true);
    const auto near = mesh.jump(source, near_anchor, output_local, near_dst, 0, true);
    const auto far_owner = occupyTakeoff(mesh, far, {3, 0}, {7, 0}, 70, "far_owner");
    const auto near_owner = occupyTakeoff(mesh, near, {1, 1}, {1, 7}, 71, "near_owner");
    Route decoy{far, mesh.jump(far_anchor, overshot_sink, far_dst, far_dst)};
    mesh.ground(decoy, overshot_sink, far_dst);
    Route expected{mesh.pin(source, output_local, true), near,
                   mesh.jump(near_anchor, selected, near_dst, near_dst)};
    mesh.ground(expected, selected, near_dst);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    std::string reason;
    const bool moved = router.moveSinkAndReconnect(task, nullptr, &task, &reason);
    require(moved, reason);
    require(task.to->coord == selected && router.routeTaskIsComplete(task),
            "Moving accepted the out-of-bounds first anchor");
    require(router.route_stats.preempt_success == 1 && router.pending_route_todo.empty(),
            "Moving failed to reconnect the displaced transit in the same call");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(far_owner.task), far_owner.original);
    expectPath(mesh.route(near_owner.task), near_owner.bypass);
    mesh.audit();
}
// Choose a legal sink whose full route includes the occupied first JUMP.
// Called by case756() for 7.56_moving_keeps_bounds_after_occupied_takeoff.

void case753()
{
    checkFixedSinkAfterRefusedPath();
    checkPlacementAfterOccupiedTakeoff();
    checkUnreplaceableTakeoff();
    checkRepeatedReplacementProofs();
    checkOccupiedTakeoffPreviews();
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord source{0, 1}, sink{9, 8}, first{1, 1}, later{0, 2};
    constexpr int decoy = 90, good = 55;
    auto task = connection(mesh, source, sink);
    task.from->outline.fixed = task.to->outline.fixed = true;
    const auto dead_takeoff = mesh.jump(source, first, output_local, decoy, 0, true);
    const auto useful_takeoff = mesh.jump(source, later, output_local, good, 0, true);
    const auto dead_owner = occupyTakeoff(mesh, dead_takeoff, {0, 0}, {2, 0}, 70, "dead_owner");
    const auto useful_owner = occupyTakeoff(mesh, useful_takeoff, {1, 0}, {0, 3}, 71, "useful_owner");

    for (int x = first.x; x < sink.x; ++x)
        for (int entry = 0; entry < 4; ++entry)
            for (int lane = 0; lane < 4; ++lane)
                mesh.jump({x, 1}, {x + 1, 1}, decoy + entry, decoy + lane, lane);
    for (int lane = 0; lane < 4; ++lane)
        mesh.arc({sink.x, 1}, CB_NODE_DST, decoy + lane, CB_NODE_LOCAL, 181 + lane);

    Route expected{mesh.pin(source, output_local, true), useful_takeoff};
    for (int x = later.x; x < 5; ++x)
    {
        for (int lane = 0; lane < 3; ++lane)
        {
            mesh.jump({x, 2}, {x + 1, 2}, good, decoy + lane, lane);
            for (int entry = 0; entry < 3; ++entry)
                mesh.jump({x, 2}, {x + 1, 2}, decoy + entry, decoy + lane, lane);
        }
        expected.push_back(mesh.jump({x, 2}, {x + 1, 2}, good, good, 3));
    }
    for (int lane = 0; lane < 3; ++lane)
        mesh.arc({5, 2}, CB_NODE_DST, decoy + lane, CB_NODE_LOCAL, 181 + lane);
    expected.push_back(mesh.jump({5, 2}, {5, 3}, good, good));
    expected.push_back(mesh.jump({5, 3}, {9, 7}, good, good));
    expected.push_back(mesh.jump({9, 7}, sink, good, good));
    mesh.ground(expected, sink, good);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    const auto before = work(Engine::moving_destination);
    pnr::RouteDesign::ActiveRouteRequest request(router, task, true);
    const bool complete = traceMovingConnection(router, task, true,
                                               MovingForwardProbe::before_endpoint_relocation);
    require(request.finish(complete), "an expensive occupied anchor prevented the later Takeoff proof");
    require(work(Engine::moving_destination) - before <= 2 * full_search_states_per_hop,
            "one occupied anchor used the shared suffix allowance");
    require(router.route_stats.preempt_success == 1 && router.pending_route_todo.empty(),
            "the cut did not finish the useful owner's replacement in the same call");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(dead_owner.task), dead_owner.original);
    expectPath(mesh.route(useful_owner.task), useful_owner.bypass);
    mesh.audit();
}
// Prove a path from a later occupied Takeoff before publishing its owner's bypass.
// Called by runRoutingEngineRegression() for 7.53_moving_checks_later_occupied_takeoff.

} // namespace routing_engines
