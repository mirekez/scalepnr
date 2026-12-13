#include "Mesh.h"
#include "MovingLimits.h"
#include "TraceRouteBackward.h"

#include <array>
#include <tuple>

namespace routing_engines
{

static void checkDisconnectedScan(Mesh &mesh, const Task &task)
{
    using namespace fpga;
    constexpr size_t work_limit = 8000;
    size_t work_left = work_limit;
    const pnr::BackwardTakeoffProbe no_takeoff = [](Tile &, int, pnr::BackwardTakeoffChoice &) { return false; };
    pnr::RouteEndpoints endpoints;
    endpoints.driver_probe = &no_takeoff;
    endpoints.placement_allowed = [](Tile &) { return false; };
    auto &sink = mesh.tile(task.to->coord);
    auto index = pnr::buildBackwardResolveIndex(Device::current(), sink.coord, 12);
    const pnr::BackwardTakeoffCancel stop = [&] { return mesh.router.routeStageSearchCancelled(); };
    endpoints.search_cancel = &stop;
    pnr::TraceRouteBackward trace;
    trace.docking = &endpoints;
    trace.engine = Engine::moving_trunk;
    trace.moving_work_left = &work_left;
    const auto route = runIsolatedMovingTrace(mesh.router, task.net_name, [&]
    {
        return trace.run(sink, NodeMask{0, 1} << input_local, task.from->coord,
                                     index, nullptr, nullptr, {}, nullptr);
    });
    require(!route.success && route.expansion_limit_reached && work_left == 0 &&
                route.expansions_used == work_limit,
            "the disconnected Grounding did not stop at its shared placement work limit");
}
// Check the disconnected placement scan's expansion limit with a short, explicit allowance.
// Called by checkTrunkScan() when the fixture has no usable driver placement.

static void checkTrunkScan(bool has_short_takeoff)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 5}, sink{9, 5}, alternative{9, 6}, extra_relay{8, 6};
    constexpr std::array corridor{
        Coord{1, 3}, Coord{2, 3}, Coord{3, 3}, Coord{4, 3}, Coord{5, 3},
        Coord{6, 3}, Coord{7, 3}, Coord{8, 3}, Coord{8, 4},
    };
    constexpr int transit_dst = 90, lanes = 4, terminal_dst = 32, roots_per_relay = 14;
    auto task = connection(mesh, source, sink);
    for (size_t i = 1; i < corridor.size(); ++i)
        for (int from = 0; from < lanes; ++from)
            for (int to = 0; to < lanes; ++to)
                mesh.jump(corridor[i - 1], corridor[i], transit_dst + from, transit_dst + to, to);
    for (int from = 0; from < lanes; ++from)
        for (int to = 0; to < lanes; ++to)
            mesh.jump(corridor.back(), extra_relay, transit_dst + from, transit_dst + to, to);
    for (size_t i = 0; i < 2; ++i)
        for (int lane = 0; lane < roots_per_relay; ++lane)
        {
            const int arrival = terminal_dst + i * roots_per_relay + lane;
            for (int from = 0; from < lanes; ++from)
                mesh.jump(i == 0 ? corridor.back() : extra_relay, sink, transit_dst + from, arrival, lane);
            mesh.arc(sink, CB_NODE_DST, arrival, CB_NODE_LOCAL, input_local);
        }

    Route expected;
    if (has_short_takeoff)
    {
        constexpr int short_dst = terminal_dst + 2 * roots_per_relay;
        mesh.packable(alternative);
        expected = {mesh.pin(alternative, output_local, true),
                    mesh.jump(alternative, sink, output_local, short_dst, 14, true)};
        mesh.ground(expected, sink, short_dst);
    }
    mesh.finalize();
    mesh.router.moving_stage = mesh.router.moving_trunks_stage = true;
    if (has_short_takeoff)
    {
        const auto before = work(Engine::moving_trunk);
        std::string reason;
        pnr::RouteDesign::MovingConnectionFailure parent;
        const bool complete = mesh.router.routeWithDriverMoving(task, nullptr, &reason,
            nullptr, nullptr, nullptr, &parent);
        require(complete, "the placement scan missed the short Takeoff: " + reason);
        const auto expanded = work(Engine::moving_trunk) - before;
        require(expanded < 2 * roots_per_relay * 2000 + 100,
                "a short Takeoff behind the first Grounding entries took " + std::to_string(expanded) + " states");
        expectPath(mesh.route(task), expected);
        require(task.from->coord == alternative, "the short Takeoff did not select the expected placement");
    }
    else
    {
        checkDisconnectedScan(mesh, task);
        require(task.from->coord == source, "the disconnected trunk moved the driver");
    }
    require(mesh.router.pending_route_todo.empty(), "the placement scan queued work");
    mesh.audit();
}
// Check a short placement behind expensive Grounding entries and bound a scan with no placement.
// Called by case823() for the reachable and disconnected variants.

static void checkMovingTakeoffOvershoot()
{
    Mesh mesh;
    constexpr Coord source{9, 4}, sink{2, 4}, overshooting_source{1, 4}, overshooting_relay{8, 4};
    constexpr Coord usable_source{4, 6}, usable_relay{4, 7};
    auto task = connection(mesh, source, sink);
    task.to->outline.fixed = true;
    mesh.packable(overshooting_source);
    mesh.packable(usable_source);
    mesh.line({overshooting_source, overshooting_relay, sink});
    const auto expected = mesh.line({usable_source, usable_relay, sink});
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    pnr::RouteDesign::MovingConnectionFailure parent;
    std::string reason;
    require(router.routeWithDriverMoving(task, nullptr, &reason, nullptr, nullptr, nullptr, &parent),
            "the backward placement scan stopped at a Takeoff six Tiles past the sink: " + reason);
    require(task.from->coord == usable_source, "selected a driver placement with an overshooting Takeoff");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Find the legal driver placement after rejecting a suffix containing an overshooting forward JUMP.
// Called by case823() with both takeoffs physically available.

static void checkOccupiedGroundingScan()
{
    using namespace fpga;
    Mesh mesh(18, 10);
    constexpr Coord source{2, 4}, sink{14, 4}, short_relay{8, 6};
    constexpr int decoy = 32, usable = 70, transit = 90, lanes = 6;
    auto request = connection(mesh, source, sink);
    request.from->outline.fixed = request.to->outline.fixed = true;
    for (int x = 8; x < 13; ++x)
        for (int from = 0; from < lanes; ++from)
            for (int to = 0; to < lanes; ++to)
                mesh.jump({x, 4}, {x + 1, 4}, transit + from, transit + to, to);
    for (int from = 0; from < lanes; ++from)
        mesh.jump({13, 4}, sink, transit + from, decoy);
    mesh.arc(sink, CB_NODE_DST, decoy, CB_NODE_LOCAL, input_local);

    Route expected{mesh.pin(source, output_local, true),
                   mesh.jump(source, short_relay, output_local, usable, 0, true),
                   mesh.jump(short_relay, sink, usable, usable)};
    mesh.ground(expected, sink, usable);
    const auto transit_owner = [&](Coord driver_at, Coord relay, Coord load_at,
                                   int dst, std::string_view name)
    {
        constexpr int arrival = 81, input = 82;
        auto &driver = mesh.cell(driver_at, std::string(name) + "_driver", {{"O", true}});
        auto &load = mesh.cell(load_at, std::string(name) + "_sink", {{"I0", false}});
        auto task = mesh.task(mesh.net(driver, "O", load, "I0", name), driver, load);
        Route original{mesh.pin(driver_at, output_local, true),
                       mesh.jump(driver_at, relay, output_local, arrival, 7, true),
                       mesh.jump(relay, sink, arrival, dst, 9),
                       mesh.jump(sink, load_at, dst, input, 7)};
        mesh.ground(original, load_at, input);
        Route bypass{original[0], original[1], mesh.jump(relay, load_at, arrival, input, 8)};
        mesh.ground(bypass, load_at, input);
        return std::tuple{task, original, bypass};
    };
    // Build a complete transit owner and a direct bypass from its retained arrival.
    // Called for each of the two occupied Grounding entries in this fixture.
    const auto [early_owner, early_route, early_bypass] = transit_owner({12, 2}, {13, 2}, {14, 1}, decoy, "early");
    const auto [later_owner, later_route, later_bypass] = transit_owner({11, 7}, {12, 7}, {14, 8}, usable, "later");
    mesh.finalize();
    mesh.store(early_owner, early_route);
    mesh.store(later_owner, later_route);
    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    const auto before = work(Engine::moving_trunk);
    std::string reason;
    const bool connected = router.moveUnfinishedTrunk(request, nullptr, &reason);
    require(connected, reason);
    const auto expanded = work(Engine::moving_trunk) - before;
    require(expanded < 2 * pnr::route_detail::full_search_states_per_hop + 200,
            "the first occupied Grounding delayed the short proof by " + std::to_string(expanded) + " states");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(early_owner), early_route);
    expectPath(mesh.route(later_owner), later_bypass);
    require(router.route_stats.preempt_success == 1 && router.pending_route_todo.empty(),
            "the short occupied Grounding left its transit owner unfinished");
    mesh.audit();
}
// Check a short occupied Grounding after an unrelated transit corridor with no Takeoff.
// Called by case823() to exercise budget ordering in the occupied scan.

void case823()
{
    checkTrunkScan(true);
    checkTrunkScan(false);
    checkMovingTakeoffOvershoot();
    checkOccupiedGroundingScan();
}
// Run the free and occupied placement scans and the overshoot case.
// Called by runRoutingEngineRegression() for 8.23_moving_scans_grounding_entries_before_deepening.

} // namespace routing_engines
