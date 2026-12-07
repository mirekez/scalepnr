#include "Mesh.h"

#include <array>

namespace routing_engines
{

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
    const auto before = work(Engine::moving_trunk);
    std::string reason;
    pnr::RouteDesign::MovingConnectionFailure parent;
    const bool complete = mesh.router.routeWithDriverMoving(task, nullptr, &reason,
        nullptr, nullptr, nullptr, &parent);
    const auto expanded = work(Engine::moving_trunk) - before;
    require(complete == has_short_takeoff, "unexpected placement scan result: " + reason);
    if (has_short_takeoff)
    {
        require(expanded < 2 * roots_per_relay * 2000 + 100,
                "a short Takeoff behind the first Grounding entries took " + std::to_string(expanded) + " states");
        expectPath(mesh.route(task), expected);
        require(task.from->coord == alternative, "the short Takeoff did not select the expected placement");
    }
    else
    {
        require(reason.contains("exhausted its placement scan allowance"),
                "the disconnected trunk did not stop at its placement scan allowance: " + reason);
        require(expanded <= 17 * 32768 && task.from->coord == source,
                "the disconnected trunk exceeded its allowance or moved the driver");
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

void case823()
{
    checkTrunkScan(true);
    checkTrunkScan(false);
    checkMovingTakeoffOvershoot();
}
// Run the placement scan and overshoot cases.
// Called by runRoutingEngineRegression() for 8.23_moving_scans_grounding_entries_before_deepening.

} // namespace routing_engines
