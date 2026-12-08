#include "Mesh.h"

namespace routing_engines
{

void case56()
{
    using namespace fpga;
    Mesh mesh(16, 10);
    constexpr Coord driver{3, 3}, cut{3, 4}, landing{4, 4}, owner_sink{12, 4};
    constexpr Coord requester_sink{7, 4}, blocked_relay{11, 5};
    constexpr int entry = 70, lane_dst = 80, lanes = 8, blocked_joint = 76;
    auto requester = connection(mesh, cut, requester_sink);
    requester.fanout = true;
    auto owner = connection(mesh, driver, owner_sink);
    const auto requested = mesh.line({cut, landing, requester_sink});
    Route original{mesh.pin(driver, output_local, true),
                   mesh.jump(driver, cut, output_local, entry, 0, true),
                   mesh.jump(cut, landing, entry), mesh.jump(landing, owner_sink, landing_node)};
    mesh.ground(original, owner_sink, landing_node);
    for (int to = 0; to < lanes; ++to)
    {
        mesh.jump(cut, {4, 5}, entry, lane_dst + to, to);
        for (int x = 4; x < blocked_relay.x; ++x)
            for (int from = 0; from < lanes; ++from)
                mesh.jump({x, 5}, {x + 1, 5}, lane_dst + from, lane_dst + to, to);
        mesh.jump(blocked_relay, owner_sink, lane_dst + to, landing_node, 0, false, blocked_joint);
    }
    mesh.finalize();
    mesh.store(owner, original);
    auto &relay = mesh.tile(blocked_relay);
    relay.input_joint_reservations_initialized = true;
    relay.input_joint_reservations.emplace_back(nullptr, NodeMask{0, 1} << blocked_joint);

    auto &router = mesh.router;
    router.fanout_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::FANOUT_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest scope(router, requester, false);
    const auto before = work(Engine::preemption_replacement);
    require(!pnr::RouteDesign::preemptTakeoff(&router, requested[1], requester, true,
                                              nullptr, false, false, requested),
            "the cut was accepted without a free replacement for its owner");
    const auto expanded = work(Engine::preemption_replacement) - before;
    require(expanded == 2 * pnr::route_detail::full_search_states_per_hop,
            "the refused Fanout replacement used " + std::to_string(expanded) + " states");
    require(!scope.finish(false), "the refused Takeoff reported a completed connection");
    require(!router.route_stage_failed && router.route_stats.preempt_success == 0 &&
            router.pending_route_todo.empty(), "the exhausted cut changed the stage or published work");
    expectPath(mesh.route(owner), original);
    mesh.audit();
}
// Limit one Fanout Takeoff proof when its displaced branch has no usable replacement.
// Called by runRoutingEngineRegression() for 5.6_fanout_limits_replacement_work.
// Each lane needs its own resolved SRC and DST at each Crossbar.

} // namespace routing_engines
