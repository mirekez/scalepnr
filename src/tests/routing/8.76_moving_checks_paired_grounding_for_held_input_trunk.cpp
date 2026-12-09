#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case876()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(30, 16);
    constexpr Coord source{2, 9}, departure{22, 6}, sink{23, 6};
    constexpr Coord owner_source{22, 11}, rejoin{24, 6}, first_load{26, 6}, second_load{25, 8};
    constexpr int owner_dst = 91, sink_dst = 92, rejoin_dst = 93, request_dst = 94;
    auto request = connection(mesh, source, sink);
    const auto enclosing = connection(mesh, {3, 12}, {5, 13});
    const auto incumbent = connection(mesh, owner_source, first_load);
    auto &load = mesh.cell(second_load, "second_transit_load", {{"I0", false}});
    mesh.net(*incumbent.from, "O", load, "I0", "request");
    const auto sibling = mesh.task(*incumbent.net, *incumbent.from, load);

    const Route owner_prefix{mesh.pin(owner_source, output_local, true),
        mesh.jump(owner_source, departure, output_local, owner_dst, 0, true)};
    const auto contested = mesh.jump(departure, sink, owner_dst, sink_dst);
    const auto old_return = mesh.jump(sink, rejoin, sink_dst, rejoin_dst);
    const auto primary_tail = mesh.jump(rejoin, first_load, rejoin_dst);
    const auto sibling_tail = mesh.jump(rejoin, second_load, rejoin_dst);
    auto original = owner_prefix;
    original.insert(original.end(), {contested, old_return, primary_tail});
    mesh.ground(original, first_load, landing_node);
    Route sibling_suffix{sibling_tail};
    sibling_suffix.front().pos = ROUTE_POS_FORK;
    sibling_suffix.front().owns_dst = false;
    mesh.ground(sibling_suffix, second_load, landing_node);

    auto bypass_prefix = owner_prefix;
    bypass_prefix.push_back(mesh.jump(departure, {22, 7}, owner_dst));
    bypass_prefix.push_back(mesh.jump({22, 7}, {23, 7}, landing_node));
    bypass_prefix.push_back(mesh.jump({23, 7}, rejoin, landing_node, rejoin_dst));
    auto bypass = bypass_prefix;
    bypass.push_back(primary_tail);
    mesh.ground(bypass, first_load, landing_node);
    auto sibling_bypass = bypass_prefix;
    sibling_bypass.push_back(sibling_tail);
    mesh.ground(sibling_bypass, second_load, landing_node);

    Route expected{mesh.pin(source, output_local, true),
        mesh.jump(source, {7, 8}, output_local, landing_node, 0, true),
        mesh.jump({7, 8}, {12, 7}, landing_node), mesh.jump({12, 7}, {17, 6}, landing_node),
        mesh.jump({17, 6}, departure, landing_node, request_dst)};
    mesh.arc(departure, CB_NODE_DST, request_dst, CB_NODE_SRC, contested.jump);
    auto last = contested;
    last.local = request_dst;
    expected.push_back(last);
    mesh.ground(expected, sink, sink_dst);
    mesh.finalize();
    mesh.store(incumbent, original);
    const auto &live_incumbent = mesh.route(incumbent);
    Route original_sibling(live_incumbent.begin(), live_incumbent.begin() + owner_prefix.size() + 2);
    for (auto &wire : original_sibling)
    {
        wire.shared = true;
        wire.owns_landing = false;
    }
    require(pnr::commitPreparedRoute(sibling_suffix), "cannot lease the incumbent's second tail");
    fillTilePinEndpoint(sibling_suffix.back(), load, "I0", TILE_PIN_INPUT);
    original_sibling.insert(original_sibling.end(), sibling_suffix.begin(), sibling_suffix.end());
    load.wires.push_back(std::move(original_sibling));
    const size_t sibling_binding = attachNetRoute(*incumbent.net, load, 0, incumbent.from, &load,
        incumbent.from_port, sibling.to_port, sibling.net_name);
    registerNetRouteTiles(*incumbent.net, load.wires.front(), sibling_binding);
    mesh.audit();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    pnr::RouteDesign::ActiveRouteRequest parent(router, enclosing, false);
    const bool connected = router.reconnectPlacedConnection(request, MovingForwardProbe::before_endpoint_relocation);
    require(connected && parent.finish(connected), "the held input trunk missed the free approach to the paired JUMP");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_occupied_grounding") && event.contains("success=true");
    }), "the placed probe did not prove the incumbent's shared return");
    require(request.from->coord == source && request.to->coord == sink,
            "the held input trunk changed its placed endpoints");
    require(router.route_stats.preempt_success == 2,
            "the paired Grounding did not replace exactly the two transit branches");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(incumbent), bypass);
    expectPath(mesh.route(sibling), sibling_bypass);
    mesh.audit();
}
// Route a held input trunk through a paired Grounding and preserve both tails of the shared incumbent.
// Called by runRoutingEngineRegression() for 8.76_moving_checks_paired_grounding_for_held_input_trunk.

} // namespace routing_engines
