#include "Mesh.h"
#include "TraceRouteCommon.h"
#include "TraceRouteForward.h"

namespace routing_engines
{

static void checkDeepMovingPlacement(bool competing_takeoff)
{
    using namespace fpga;
    Mesh mesh(10, 10);
    constexpr Coord source{0, 4}, first{1, 4}, original{2, 4}, selected{4, 9}, alternate{6, 0};
    constexpr int lanes = 5, decoy_dst = 70, idle_dst = 81;
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(original, "sink", {{"I0", false}}, true);
    auto &signal = mesh.net(driver, "O", sink, "I0", "signal");
    auto request = mesh.task(signal, driver, sink);
    mesh.packable(selected);
    const auto deep_route = mesh.line({source, first, {1, 5}, {2, 5}, {2, 6},
                                       {3, 6}, {3, 7}, {4, 7}, {4, 8}, selected});
    Route alternate_route;
    if (competing_takeoff)
    {
        mesh.packable(alternate);
        alternate_route = mesh.line({source, {0, 3}, {1, 3}, {1, 2}, {2, 2},
                                     {2, 1}, {3, 1}, {4, 1}, {5, 1}, alternate});
    }

    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(first, original, anchor_node, decoy_dst + lane, lane);
        for (int x = 2; x < 7; ++x)
        {
            const auto exit = mesh.jump({x, 4}, {x + 1, 4}, decoy_dst, decoy_dst + lane, lane);
            for (int arrival = 1; arrival < lanes; ++arrival)
                mesh.arc({x, 4}, CB_NODE_DST, decoy_dst + arrival, CB_NODE_SRC, exit.jump);
        }
    }

    // This departure belongs to a different arrival from every explored decoy.
    mesh.jump({7, 4}, {8, 4}, idle_dst, idle_dst);
    mesh.finalize();

    if (competing_takeoff)
    {
        pnr::RouteEndpoints endpoints{[&](Tile &tile, int dst, bool owned, Route &terminal)
        {
            if (dst != anchor_node || (tile.coord != selected && tile.coord != alternate) ||
                !pnr::targetDstCanEnterPin(tile, dst, NodeMask{0, 1} << input_local, owned))
                return false;
            const auto &route = tile.coord == alternate ? alternate_route : deep_route;
            terminal.assign(route.end() - 2, route.end());
            return true;
        }};
        endpoints.placement_allowed = [&](const Tile &tile)
        {
            return tile.coord == selected || tile.coord == alternate;
        };
        const auto trace = pnr::routeForwardToPlacement(
            {{&mesh.tile(source), output_local, CB_NODE_LOCAL}}, endpoints,
            pnr::route_detail::moving_trace_budget, nullptr, {}, original,
            nullptr, nullptr, {}, Engine::moving_destination, 10, false,
            pnr::route_detail::full_search_states_per_hop, {}, nullptr, true);
        require(trace.success && trace.fragments.back().from == alternate,
                "Moving extended the capped JUMP before trying the other Takeoff");
        expectPath(trace.fragments, Route(alternate_route.begin() + 1, alternate_route.end()));
        mesh.audit();
        return;
    }

    mesh.router.moving_stage = true;
    const auto before = work(Engine::moving_destination);
    std::string reason;
    const bool routed = mesh.router.moveSinkAndReconnect(request, nullptr, &request, &reason);
    const auto expanded = work(Engine::moving_destination) - before;
    require(routed, "the first Landing lost its deeper route after " +
            std::to_string(expanded) + " states: " + reason);
    require(expanded > pnr::route_detail::full_search_states_per_hop,
            "the complete move did not use more than the initial Landing allowance");
    require(sink.coord == selected && mesh.router.routeTaskIsComplete(request),
            "Moving did not complete the only reachable sink placement");
    expectPath(mesh.route(request), deep_route);
    mesh.audit();
}
// Check the root's remaining allowance when there is one or more physical Takeoffs.
// Called by case7119() for the single and competing first JUMPs.
// Each decoy lane requires its own physical JUMP and directed edges from every arrival.

void case7119()
{
    checkDeepMovingPlacement(false);
    checkDeepMovingPlacement(true);
}
// Exercise deep placement and the packed-sink retrace with and without a competing Takeoff.
// Called by runRoutingEngineRegression() for 7.119_moving_keeps_work_for_deep_first_landing.

} // namespace routing_engines
