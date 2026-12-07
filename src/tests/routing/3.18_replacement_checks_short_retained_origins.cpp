#include "Mesh.h"

namespace routing_engines
{

void case318()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord owner_source{1, 5}, prefix{2, 5}, earlier{7, 5};
    constexpr Coord cut{8, 5}, landing{9, 5}, owner_sink{8, 6}, request_sink{9, 4};
    constexpr int prefix_dst = 71, earlier_dst = 72, cut_dst = 73, finish = 74;
    constexpr int lanes = 14, first_lane_dst = 80;
    auto requester = connection(mesh, cut, request_sink);
    const auto request = mesh.line({cut, landing, request_sink});
    auto &driver = mesh.cell(owner_source, "retained_driver", {{"O", true}});
    auto &load = mesh.cell(owner_sink, "retained_sink", {{"I0", false}});
    auto &net = mesh.net(driver, "O", load, "I0", "retained_transit");
    auto victim = mesh.task(net, driver, load);
    Route original{mesh.pin(owner_source, output_local, true),
                   mesh.jump(owner_source, prefix, output_local, prefix_dst, 0, true),
                   mesh.jump(prefix, earlier, prefix_dst, earlier_dst),
                   mesh.jump(earlier, cut, earlier_dst, cut_dst),
                   mesh.jump(cut, landing, cut_dst),
                   mesh.jump(landing, owner_sink, landing_node, finish)};
    mesh.ground(original, owner_sink, finish);
    Route bypass{original[0], original[1], original[2],
                 mesh.jump(earlier, owner_sink, earlier_dst, finish)};
    mesh.ground(bypass, owner_sink, finish);
    mesh.jump(cut, {8, 4}, cut_dst);
    for (int x = 8; x > 3; --x)
        mesh.jump({x, 4}, {x - 1, 4}, landing_node);
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump({3, 4}, {3, 5}, landing_node, first_lane_dst + lane, lane);
        for (int y = 5; y < 9; ++y)
            for (int arrival = 0; arrival < lanes; ++arrival)
                mesh.jump({3, y}, {3, y + 1}, first_lane_dst + arrival,
                          first_lane_dst + lane, lane);
        mesh.jump({3, 9}, {2, 8}, first_lane_dst + lane);
    }
    mesh.jump({2, 8}, owner_sink, landing_node, finish);
    mesh.store(victim, original);
    mesh.finalize();
    mesh.router.route_preemption_enabled = true;
    const auto before = work(Engine::preemption_replacement);
    const bool routed = mesh.router.routeNetTask(requester);
    const auto expanded = work(Engine::preemption_replacement) - before;
    require(routed && expanded < 256, "the latest retained origin spent the proof before the short earlier bypass");
    expectPath(mesh.route(requester), request);
    expectPath(mesh.route(victim), bypass);
    require(mesh.router.route_stats.preempt_success == 1, "the requester did not use the proved cut");
    mesh.audit();
}
// Prove the short replacement from an earlier retained arrival before deepening the first.
// Called by runRoutingEngineRegression() for 3.18_replacement_checks_short_retained_origins.
// Each lane needs its own physical arc through the decoy corridor.

} // namespace routing_engines
