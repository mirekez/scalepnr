#include "Mesh.h"

#include <algorithm>
#include <array>
#include <format>

namespace routing_engines
{

static void checkShortPlacedArrival()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(32, 22);
    constexpr Coord driver{22, 7}, sink{7, 13};
    constexpr Coord first_arrival{27, 11}, relay{25, 12};
    auto request = connection(mesh, driver, sink);
    const auto expected = mesh.line({driver, first_arrival, relay, sink});

    constexpr int first_decoy_dst = 80, lanes = 14;
    constexpr std::array dead_end{
        Coord{10, 12}, Coord{11, 11}, Coord{12, 11}, Coord{13, 12},
        Coord{14, 12}, Coord{15, 11}, Coord{16, 11}, Coord{17, 10},
    };
    for (int lane = 0; lane < lanes; ++lane)
    {
        for (size_t tile = 0; tile + 1 < dead_end.size(); ++tile)
        {
            const auto jump = mesh.jump(dead_end[tile + 1], dead_end[tile], first_decoy_dst,
                                        first_decoy_dst + lane, lane);
            for (int predecessor = 1; predecessor < lanes; ++predecessor)
                mesh.arc(dead_end[tile + 1], CB_NODE_DST, first_decoy_dst + predecessor,
                         CB_NODE_SRC, jump.jump);
        }
        const auto ingress = mesh.jump(dead_end.front(), sink, first_decoy_dst + lane, 120 + lane, lane);
        mesh.arc(sink, CB_NODE_DST, ingress.dst, CB_NODE_LOCAL, input_local);
    }
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_preemption_enabled = false;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    const auto before = work(Engine::moving_trunk) + work(Engine::forward_join);
    const bool connected = router.routeWithDriverMoving(request, nullptr, &reason, nullptr, nullptr,
                                                       nullptr, &failure);
    const auto expanded = work(Engine::moving_trunk) + work(Engine::forward_join) - before;
    require(active.finish(connected), reason);
    require(expanded > 0 && expanded <= full_search_states_per_hop,
            std::format("the placed Takeoff used {} states", expanded));
    require(router.routeTaskIsComplete(request) && request.from->coord == driver && request.to->coord == sink,
            "the short search did not complete at both existing placements");
    expectPath(mesh.route(request), expected);
    require(router.pending_route_todo.empty(), "the placed proof left unfinished connections");
    mesh.audit();
}
// Check that a held input finds the short route to its existing driver within one bounded pass.
// Called by case871() with a three-JUMP route.

static bool completedRemoteDriverProof(const std::string &event)
{
    return event.contains("success=true") &&
           (event.contains("phase=held_input_free_route ") ||
            event.contains("phase=source_wider_held_arrivals "));
}
// Accept either fixed-driver search that proves the wider route before relocation.
// Called by checkLongerPlacedArrival() and checkRemoteLongerSuffix().

static void checkLongerPlacedArrival(bool remote)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(remote ? 24 : 10, 10);
    const Coord driver{remote ? 20 : 8, 1};
    const Coord sink{remote ? 7 : 3, 8};
    const Coord relay{remote ? 8 : 6, 6};
    constexpr int relay_local = 43;
    auto request = connection(mesh, driver, sink);
    const auto expected = remote
        ? mesh.line({driver, {19, 2}, {15, 3}, {12, 4}, relay, {1, 7}, sink})
        : mesh.line({driver, {8, 2}, {7, 3}, {6, 4}, relay, {4, 7}, sink});
    const auto &departure = expected[5];
    mesh.tile(relay).cb_type->dst_src[departure.local].nodes.clearBit(departure.jump);
    mesh.arc(relay, CB_NODE_DST, departure.local, CB_NODE_LOCAL, relay_local);
    mesh.arc(relay, CB_NODE_LOCAL, relay_local, CB_NODE_SRC, departure.jump);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    const bool connected = router.routeWithDriverMoving(request, nullptr, &reason, nullptr,
                                                         nullptr, nullptr, &failure);
    require(active.finish(connected), reason);
    require(std::ranges::any_of(router.failure_decisions, [remote](const auto &event)
    {
        return remote ? completedRemoteDriverProof(event) :
            event.contains("phase=source_ordinary_held_arrivals ") && event.contains("success=true");
    }), "the held input skipped its longer fixed-driver arrival proof");
    require(request.from->coord == driver && request.to->coord == sink,
            "the longer placed proof moved an endpoint");
    expectPath(mesh.route(request), expected);
    mesh.audit();
}
// Connect a held input through a LOCAL relay after its shallow first-arrival proof exhausts.
// Called by case871() for nearby and remote six-JUMP routes.

static void checkRemoteLongerSuffix()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(18, 58);
    constexpr Coord driver{11, 55}, sink{11, 2};
    auto request = connection(mesh, driver, sink);
    const auto expected = mesh.line({driver, {11, 54}, {11, 48}, {15, 44},
        {11, 40}, {11, 34}, {4, 29}, {11, 25}, {11, 19}, {11, 13},
        {11, 7}, {4, 2}, {5, 3}, sink});
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_preemption_enabled = false;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    const bool connected = router.routeWithDriverMoving(request, nullptr, &reason, nullptr, nullptr,
                                                       nullptr, &failure);
    require(active.finish(connected), reason);
    require(std::ranges::any_of(router.failure_decisions, completedRemoteDriverProof),
            "the wider held-input proof stopped before the twelve-JUMP suffix");
    require(request.from->coord == driver && request.to->coord == sink,
            "the wider held-input proof moved an endpoint");
    expectPath(mesh.route(request), expected);
    mesh.audit();
}
// Connect a remote held input whose free first Takeoff needs twelve further JUMPs.
// Called by case871() after the shallow placed proofs.

static void checkNearbyWiderFirstArrival()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(16, 14);
    constexpr Coord driver{9, 8}, sink{9, 9};
    auto request = connection(mesh, driver, sink);
    const auto expected = mesh.line({driver, {3, 4}, {3, 10}, {8, 11}, {3, 11}, {3, 9}, sink});
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_preemption_enabled = false;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    std::string reason;
    const bool connected = router.routeWithDriverMoving(request, nullptr, &reason, nullptr, nullptr,
                                                       nullptr, nullptr, /*fixed_endpoints=*/true);
    require(connected && router.routeTaskIsComplete(request), reason);
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_nearby_wider_first_arrivals") && event.contains("success=true");
    }), "the nearby driver missed the proof from its free wider first arrival");
    require(request.from->coord == driver && request.to->coord == sink,
            "the wider first-arrival proof moved an endpoint");
    expectPath(mesh.route(request), expected);
    mesh.audit();
}
// Find the six-JUMP route from a nearby driver through its wider first arrival.
// Called by case871() for the free route around the congested sink Crossbar.

void case871()
{
    checkShortPlacedArrival();
    checkLongerPlacedArrival(false);
    checkLongerPlacedArrival(true);
    checkRemoteLongerSuffix();
    checkNearbyWiderFirstArrival();
}
// Check short and longer routes from a placed driver's first arrivals within the held-input corridors.
// Called by runRoutingEngineRegression() for 8.71_moving_joins_short_placed_takeoff_arrivals.

} // namespace routing_engines
