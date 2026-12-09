#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

static void checkPairedReverseGrounding(bool protect_owner, bool retained_on_sink = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(26, 22);
    constexpr Coord driver{15, 2}, sibling{13, 9}, sink{12, 7};
    const Coord retained = retained_on_sink ? sink : Coord{12, 8};
    constexpr Coord west{7, 8}, relay{7, 5}, relay_end{8, 6}, departure{9, 7};
    constexpr int bridge_local = 140, requester_arrival = 70, taken_arrival = 71;
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &stable_sink = mesh.cell(sibling, "existing_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", stable_sink, "I0", "request");
    const auto stable = mesh.task(*request.net, *request.from, stable_sink);
    const auto stable_path = mesh.line({driver, retained, sibling});

    Route expected{stable_path[0], stable_path[1], mesh.jump(retained, west, landing_node),
        mesh.jump(west, relay, landing_node),
        mesh.jump(relay, relay_end, bridge_local, landing_node, 2, true),
        mesh.jump(relay_end, departure, landing_node, requester_arrival)};
    mesh.arc(relay, CB_NODE_DST, landing_node, CB_NODE_LOCAL, bridge_local);
    const auto paired = mesh.jump(departure, sink, requester_arrival, taken_arrival);
    expected.push_back(paired);
    mesh.ground(expected, sink, taken_arrival);

    if (retained_on_sink)
    {
        constexpr Coord neighbor{11, 7};
        constexpr int first_decoy_arrival = 80;
        int departure_dst = landing_node;
        for (int lane = 0; lane < pnr::COMBINATORIAL_TILE_VISIT_LIMIT + 1; ++lane)
        {
            const int neighbor_dst = first_decoy_arrival + 2 * lane;
            mesh.jump(sink, neighbor, departure_dst, neighbor_dst, lane);
            departure_dst = neighbor_dst + 1;
            mesh.jump(neighbor, sink, neighbor_dst, departure_dst, lane);
        }
        Route decoy;
        mesh.ground(decoy, sink, departure_dst, input_local, 61);
    }

    constexpr Coord owner_start{9, 10}, owner_rejoin{13, 7}, owner_end{15, 8};
    constexpr int retained_owner = 72, following_owner = 73;
    const auto owner = connection(mesh, owner_start, owner_end);
    const auto owner_first = mesh.jump(owner_start, departure, output_local, retained_owner, 0, true);
    auto owner_paired = paired;
    owner_paired.local = retained_owner;
    mesh.arc(departure, CB_NODE_DST, retained_owner, CB_NODE_SRC, paired.jump);
    const auto owner_return = mesh.jump(sink, owner_rejoin, taken_arrival, following_owner);
    const auto tail = mesh.jump(owner_rejoin, owner_end, following_owner);
    Route original{mesh.pin(owner_start, output_local, true), owner_first, owner_paired, owner_return, tail};
    mesh.ground(original, owner_end, landing_node);
    Route bypass{original[0], owner_first, mesh.jump(departure, {10, 9}, retained_owner),
        mesh.jump({10, 9}, owner_rejoin, landing_node, following_owner), tail};
    mesh.ground(bypass, owner_end, landing_node);
    mesh.finalize();
    mesh.store(stable, stable_path);
    mesh.store(owner, original);
    owner.net->route_protected = protect_owner;

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const auto before = work(Engine::backward_join);
    const bool connected = traceMovingConnection(router, request, true, MovingForwardProbe::protected_endpoint);
    require(connected != protect_owner, protect_owner ? "the protected final JUMP was displaced"
                                                     : "the reverse trace missed the retained paired Grounding");
    require(active.finish(connected) == connected, "the paired Grounding left unfinished routing work");
    require(request.from->coord == driver && request.to->coord == sink,
            "the paired approach relocated a held endpoint");
    require(work(Engine::backward_join) - before <= full_search_states_per_hop / 2,
            "the paired approach exceeded the retained reverse work allowance");
    expectPath(mesh.route(stable), stable_path);
    expectPath(mesh.route(owner), protect_owner ? original : bypass);
    if (connected)
        expectPath(mesh.route(request), expected);
    if (retained_on_sink)
    {
        const auto cut = std::ranges::find_if(router.failure_decisions, [](const auto &event)
        {
            return event.contains("RETAINED_GROUNDING_JOIN");
        });
        const auto deep = std::ranges::find_if(router.failure_decisions, [](const auto &event)
        {
            return event.contains("CONNECTION_BEGIN phase=retained_tree");
        });
        require(cut != router.failure_decisions.end() &&
                std::ranges::distance(router.failure_decisions.begin(), cut) <
                    std::ranges::distance(router.failure_decisions.begin(), deep),
                "the paired Grounding waited for a deep trace of a free path that repeats Tiles");
    }
    require(router.route_stats.preempt_success == (protect_owner ? 0 : 1),
            "the trace cut a route other than the paired transit");
    mesh.audit();
}
// Check a long retained approach to a paired final JUMP and its ordering against a free trace.
// Called by case784() with an eligible incumbent, a protected incumbent and a retained arrival on the sink.

void case784()
{
    checkPairedReverseGrounding(false);
    checkPairedReverseGrounding(true);
    checkPairedReverseGrounding(false, true);
}
// Confirm a retained Grounding can traverse a typed relay before a paired cut.
// Called by runRoutingEngineRegression() for 7.84_moving_joins_retained_paired_grounding_past_two_jumps.

} // namespace routing_engines
