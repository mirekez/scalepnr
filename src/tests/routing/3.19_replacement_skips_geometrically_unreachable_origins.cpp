#include "Mesh.h"

#include <array>

namespace routing_engines
{

void case319()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord owner_source{1, 9}, earlier{2, 9}, cut{3, 8};
    constexpr Coord landing{4, 7}, request_sink{4, 8}, owner_sink{4, 0};
    constexpr int earlier_dst = 72, cut_dst = 73, finish = 74;
    auto requester = connection(mesh, cut, request_sink);
    const auto request = mesh.line({cut, landing, request_sink});
    auto &driver = mesh.cell(owner_source, "retained_driver", {{"O", true}});
    auto &load = mesh.cell(owner_sink, "retained_sink", {{"I0", false}});
    auto &net = mesh.net(driver, "O", load, "I0", "retained_transit");
    auto victim = mesh.task(net, driver, load);
    Route original{mesh.pin(owner_source, output_local, true),
                   mesh.jump(owner_source, earlier, output_local, earlier_dst, 0, true),
                   mesh.jump(earlier, cut, earlier_dst, cut_dst),
                   mesh.jump(cut, landing, cut_dst)};
    for (int y = 7; y > 0; --y)
        original.push_back(mesh.jump({4, y}, {4, y - 1}, landing_node,
            y == 1 ? finish : landing_node));
    mesh.ground(original, owner_sink, finish);

    Route bypass(original.begin(), original.begin() + 3);
    constexpr std::array bypass_tiles{cut, Coord{2, 8}, Coord{2, 7}, Coord{2, 6},
        Coord{2, 5}, Coord{2, 4}, Coord{2, 3}, Coord{2, 2}, Coord{2, 1}, owner_sink};
    for (size_t i = 1; i < bypass_tiles.size(); ++i)
        bypass.push_back(mesh.jump(bypass_tiles[i - 1], bypass_tiles[i],
            i == 1 ? cut_dst : landing_node,
            i + 1 == bypass_tiles.size() ? finish : landing_node));
    mesh.ground(bypass, owner_sink, finish);

    constexpr int lanes = 12, lane_dst = 80;
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(earlier, {3, 9}, earlier_dst, lane_dst + lane, lane);
        for (int x = 3; x < 8; ++x)
            for (int arrival = 0; arrival < lanes; ++arrival)
                mesh.jump({x, 9}, {x + 1, 9}, lane_dst + arrival, lane_dst + lane, lane);
    }

    // Keep the reverse distance probe inside the sink Crossbar.
    for (int joint = 1000; joint < 3003; ++joint)
        mesh.arc(owner_sink, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);

    mesh.store(victim, original);
    mesh.finalize();
    mesh.router.route_preemption_enabled = true;
    const auto before = work(Engine::preemption_replacement);
    const bool routed = mesh.router.routeNetTask(requester);
    const auto expanded = work(Engine::preemption_replacement) - before;
    require(routed, "the requester did not route through its proved cut");
    require(expanded < 4000, "the eight-JUMP probe expanded an origin nine rows from the input");
    expectPath(mesh.route(requester), request);
    expectPath(mesh.route(victim), bypass);
    require(mesh.router.route_stats.preempt_success == 1, "the requester did not use the proved cut");
    mesh.audit();
}
// Prove a deep owner replacement without exploring a physically impossible short origin.
// Called by runRoutingEngineRegression() for 3.19_replacement_skips_geometrically_unreachable_origins.

} // namespace routing_engines
