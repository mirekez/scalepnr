#include "Mesh.h"
#include "TraceRouteCommon.h"

namespace routing_engines
{

void case7119()
{
    using namespace fpga;
    Mesh mesh(10, 10);
    constexpr Coord source{0, 4}, first{1, 4}, original{2, 4}, selected{4, 9};
    constexpr int lanes = 5, decoy_dst = 70, idle_dst = 81;
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(original, "sink", {{"I0", false}}, true);
    auto &signal = mesh.net(driver, "O", sink, "I0", "signal");
    auto request = mesh.task(signal, driver, sink);
    mesh.packable(selected);
    const auto expected = mesh.line({source, first, {1, 5}, {2, 5}, {2, 6},
                                     {3, 6}, {3, 7}, {4, 7}, {4, 8}, selected});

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
    expectPath(mesh.route(request), expected);
    mesh.audit();
}
// Keep the only physical Takeoff eligible until the deep placement search exhausts its root allowance.
// Called by runRoutingEngineRegression() for 7.119_moving_keeps_work_for_deep_first_landing.
// Each decoy lane requires its own physical JUMP and directed edges from every arrival.

} // namespace routing_engines
