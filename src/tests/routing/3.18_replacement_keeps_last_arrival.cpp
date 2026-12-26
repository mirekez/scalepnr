#include "Mesh.h"

#include <array>

namespace routing_engines
{

namespace
{

void checkRetainedReplacement(bool short_bypass)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord owner_source{1, 5}, prefix{2, 5}, earlier{7, 5};
    constexpr Coord cut{8, 5}, request_arrival{9, 5}, owner_sink{8, 6}, request_sink{9, 4};
    constexpr int prefix_dst = 71, earlier_dst = 72, cut_dst = 73, finish = 74;
    constexpr int lanes = 14, first_lane_dst = 80;
    auto requester = connection(mesh, cut, request_sink);
    const auto request = mesh.line({cut, request_arrival, request_sink});
    auto &driver = mesh.cell(owner_source, "retained_driver", {{"O", true}});
    auto &load = mesh.cell(owner_sink, "retained_sink", {{"I0", false}});
    auto &net = mesh.net(driver, "O", load, "I0", "retained_transit");
    auto victim = mesh.task(net, driver, load);
    Route original{mesh.pin(owner_source, output_local, true),
                   mesh.jump(owner_source, prefix, output_local, prefix_dst, 0, true),
                   mesh.jump(prefix, earlier, prefix_dst, earlier_dst),
                   mesh.jump(earlier, cut, earlier_dst, cut_dst),
                   mesh.jump(cut, request_arrival, cut_dst),
                   mesh.jump(request_arrival, owner_sink, anchor_node, finish)};
    mesh.ground(original, owner_sink, finish);
    Route bypass{original[0], original[1], original[2]};
    if (short_bypass)
    {
        mesh.jump(earlier, owner_sink, earlier_dst, finish);
        bypass.push_back(original[3]);
        bypass.push_back(mesh.jump(cut, owner_sink, cut_dst, finish));
        mesh.jump(cut, {8, 4}, cut_dst);
        for (int x = 8; x > 3; --x)
            mesh.jump({x, 4}, {x - 1, 4}, anchor_node);
        for (int lane = 0; lane < lanes; ++lane)
        {
            mesh.jump({3, 4}, {3, 5}, anchor_node, first_lane_dst + lane, lane);
            for (int y = 5; y < 9; ++y)
                for (int arrival = 0; arrival < lanes; ++arrival)
                    mesh.jump({3, y}, {3, y + 1}, first_lane_dst + arrival,
                              first_lane_dst + lane, lane);
            mesh.jump({3, 9}, {2, 8}, first_lane_dst + lane);
        }
        mesh.jump({2, 8}, owner_sink, anchor_node, finish);
    }
    else
    {
        constexpr Coord shortcut{4, 4}, outside{0, 4};
        constexpr int shortcut_dst = 75;
        mesh.jump(cut, shortcut, cut_dst, shortcut_dst);
        mesh.jump(shortcut, outside, shortcut_dst, shortcut_dst);
        mesh.jump(outside, owner_sink, shortcut_dst, finish);
        bypass.push_back(original[3]);
        constexpr std::array detour{cut, Coord{8, 4}, Coord{7, 4}, Coord{6, 4},
            Coord{5, 4}, Coord{4, 4}, Coord{3, 4}, Coord{3, 5}, Coord{3, 6},
            Coord{3, 7}, Coord{3, 8}, Coord{3, 9}, owner_sink};
        for (size_t i = 1; i < detour.size(); ++i)
            bypass.push_back(mesh.jump(detour[i - 1], detour[i], i == 1 ? cut_dst : anchor_node,
                                       i + 1 == detour.size() ? finish : anchor_node));
    }
    mesh.ground(bypass, owner_sink, finish);
    mesh.store(victim, original);
    mesh.finalize();
    mesh.router.route_preemption_enabled = true;
    const auto before = work(Engine::preemption_replacement);
    const bool routed = mesh.router.routeNetTask(requester);
    const auto expanded = work(Engine::preemption_replacement) - before;
    require(routed, "the retained origins did not reach the replacement sink");
    const size_t allowance = short_bypass ? 256 : 64;
    require(expanded <= allowance, "replacement expanded " + std::to_string(expanded) + " states");
    expectPath(mesh.route(requester), request);
    expectPath(mesh.route(victim), bypass);
    require(mesh.router.route_stats.preempt_success == 1, "the requester did not use the proved cut");
    mesh.audit();
}
// Prove either a short bypass or a twelve-JUMP suffix from the last retained arrival.
// Called by case318().
// Each lane needs its own physical arc through the decoy corridor.

} // namespace

void case318()
{
    checkRetainedReplacement(true);
    checkRetainedReplacement(false);
}
// Ignore the earlier shortcut and deepen the search from the last retained arrival.
// Called by runRoutingEngineRegression() for 3.18_replacement_keeps_last_arrival.

} // namespace routing_engines
