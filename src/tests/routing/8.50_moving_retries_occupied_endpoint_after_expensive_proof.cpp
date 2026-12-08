#include "Mesh.h"

namespace routing_engines
{

void case850()
{
    using namespace fpga;
    Mesh mesh(16, 10);
    constexpr Coord owner_source{3, 3}, retained{7, 3}, cut_tile{12, 4};
    constexpr Coord requester_arrival{13, 4}, requester_sink{13, 6}, owner_sink{12, 8};
    constexpr Coord detour_end{4, 5}, reentry{5, 6};
    constexpr int entry = 70, lane_dst = 80, lanes = 8, reentry_dst = 75;
    auto requester = connection(mesh, cut_tile, requester_sink);
    auto owner = connection(mesh, owner_source, owner_sink);
    const auto requested = mesh.line({cut_tile, requester_arrival, requester_sink});
    Route original{mesh.pin(owner_source, output_local, true),
                   mesh.jump(owner_source, retained, output_local, landing_node, 0, true),
                   mesh.jump(retained, cut_tile, landing_node, entry),
                   mesh.jump(cut_tile, requester_arrival, entry),
                   mesh.jump(requester_arrival, owner_sink, landing_node)};
    mesh.ground(original, owner_sink, landing_node);
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(cut_tile, {11, 5}, entry, lane_dst + lane, lane);
        for (int x = 11; x > 6; --x)
            for (int previous = 0; previous < lanes; ++previous)
                mesh.jump({x, 5}, {x - 1, 5}, lane_dst + previous, lane_dst + lane, lane);
        mesh.jump({6, 5}, detour_end, lane_dst + lane);
    }
    mesh.jump(detour_end, reentry, landing_node);
    mesh.jump(reentry, owner_sink, landing_node, reentry_dst);
    mesh.arc(owner_sink, CB_NODE_DST, reentry_dst, CB_NODE_LOCAL, input_local);
    constexpr Coord dead_approach{9, 7};
    constexpr int dead_arrival = 65;
    const auto dead_end = mesh.jump(dead_approach, owner_sink, output_local, dead_arrival, 0, true);
    mesh.arc(owner_sink, CB_NODE_DST, dead_arrival, CB_NODE_LOCAL, input_local);
    for (int joint = 100; joint < 2500; ++joint)
        mesh.arc(dead_approach, CB_NODE_JOINT, joint, CB_NODE_SRC, dead_end.jump);

    constexpr Coord alternate_arrival{12, 5}, alternate_sink{11, 7};
    constexpr int alternate_lane = 4, bypass_dst = 71;
    auto alternate_owner = connection(mesh, {10, 2}, alternate_sink);
    const auto alternate_path = mesh.line({{10, 2}, {11, 3}, cut_tile, alternate_arrival,
                                           alternate_sink}, output_local, input_local, alternate_lane);
    const auto &alternate_hop = alternate_path[3];
    const auto alternate_request = mesh.line({cut_tile, alternate_arrival, requester_sink},
                                             output_local, input_local, alternate_lane);
    const auto bypass = mesh.jump(alternate_hop.from, alternate_hop.to,
                                  alternate_hop.local, bypass_dst, 9);
    const auto bypass_exit = mesh.jump(alternate_arrival, alternate_sink, bypass_dst,
                                       landing_node, alternate_lane);
    mesh.finalize();
    mesh.store(owner, original);
    mesh.store(alternate_owner, alternate_path);

    auto &router = mesh.router;
    router.route_preemption_enabled = router.moving_stage = router.moving_trunks_stage = true;
    pnr::RouteDesign::ActiveRouteRequest request(router, requester, false);
    constexpr size_t allowance = 2 * pnr::route_detail::full_search_states_per_hop;
    const auto before = work(Engine::preemption_replacement);
    const std::vector<RouteCutNode> expensive_cut{{cut_tile, CB_NODE_SRC, requested[1].jump}};
    require(!router.replacePreemptedRoutes(requester, expensive_cut, requested),
            "the expensive candidate replaced its owner");
    const auto spent = work(Engine::preemption_replacement) - before;
    require(spent == allowance, "the candidate spent " + std::to_string(spent) + " states");
    expectPath(mesh.route(owner), original);

    const std::vector<RouteCutNode> alternate_cut{{alternate_hop.from, CB_NODE_SRC, alternate_hop.jump}};
    require(router.replacePreemptedRoutes(requester, alternate_cut, alternate_request),
            "the next candidate did not receive a fresh replacement allowance");
    auto replacement = alternate_path;
    replacement[3] = bypass;
    replacement[4] = bypass_exit;
    expectPath(mesh.route(alternate_owner), replacement);
    require(isRouteComplete(mesh.route(alternate_owner)), "the alternate owner lost its sink");
    require(!router.route_stage_failed && router.route_stats.preempt_success == 1 &&
            router.pending_route_todo.empty(), "the proof stopped the active request or scheduled work");
    require(!request.finish(false), "the replacement proof completed the requester");
    mesh.audit();
}
// Check that a costly endpoint proof preserves its owner and leaves the next candidate usable.
// Called by runRoutingEngineRegression() for 8.50_moving_retries_occupied_endpoint_after_expensive_proof.

} // namespace routing_engines
