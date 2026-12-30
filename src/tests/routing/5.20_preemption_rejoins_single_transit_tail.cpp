#include "Mesh.h"
#include "RouteReplacementBudget.h"

namespace routing_engines
{

enum class TransitReturnContext { moving_trunks, nested_trunk, held_destination_joint };

// Validate paired JUMP and Landing JOINT cuts while preserving the incumbent's origin and downstream DSTs.
// Called by case520() for trunk and destination moves and a blocked departure.
static void checkTransitReturn(bool has_return, bool typed_landing,
                               TransitReturnContext context = TransitReturnContext::moving_trunks,
                               bool no_departure = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(16, 28);
    constexpr Coord source{14, 12}, requester{13, 12}, relay{13, 13};
    constexpr Coord departure{12, 12}, contested{12, 13}, rejoin{12, 14}, sink{12, 27};
    constexpr int departure_dst = 72, contested_dst = 73, rejoin_dst = 74, requester_dst = 75, joint = 61;
    const bool cuts_joint = context == TransitReturnContext::held_destination_joint;
    const Coord requested_input = cuts_joint ? departure : contested;
    const auto request = connection(mesh, requester, requested_input);
    const auto incumbent = connection(mesh, source, sink);
    auto prefix_jump = mesh.jump(source, departure, output_local, departure_dst, 0, true);
    // The compact departure owns this DST in the original route.
    prefix_jump.owns_anchor = false;
    const Route prefix{mesh.pin(source, output_local, true), prefix_jump};
    const auto paired_jump = mesh.jump(departure, contested, departure_dst, contested_dst,
                                       0, false, cuts_joint ? joint : -1);
    const auto old_return = mesh.jump(contested, rejoin, contested_dst, rejoin_dst);
    Route tail;
    for (int y = rejoin.y; y < sink.y; ++y)
        tail.push_back(mesh.jump({rejoin.x, y}, {rejoin.x, y + 1}, y == rejoin.y ? rejoin_dst : anchor_node));
    mesh.ground(tail, sink, anchor_node);
    auto original = prefix;
    original.insert(original.end(), {paired_jump, old_return});
    original.insert(original.end(), tail.begin(), tail.end());

    auto bypass = prefix;
    if (!no_departure)
        bypass.push_back(mesh.jump(departure, {5, 12}, departure_dst));
    if (no_departure)
        for (int joint = 300; joint < 600; ++joint)
            mesh.arc(contested, CB_NODE_JOINT, joint, CB_NODE_SRC, old_return.jump);
    bypass.push_back(mesh.jump({5, 12}, {5, 14}, anchor_node));
    const Coord far_turn{5, cuts_joint ? 19 : 21};
    bypass.push_back(mesh.jump({5, 14}, far_turn, anchor_node));
    bypass.push_back(mesh.jump(far_turn, {5, 20}, anchor_node));
    bypass.push_back(mesh.jump({5, 20}, {5, 18}, anchor_node));
    if (cuts_joint)
    {
        if (has_return)
            bypass.push_back(mesh.jump({5, 18}, contested, anchor_node, contested_dst));
        bypass.push_back(old_return);
    }
    else
    {
        constexpr int bypass_dst = 76;
        bypass.push_back(mesh.jump({5, 18}, contested, anchor_node, bypass_dst));
        if (has_return)
            mesh.arc(contested, CB_NODE_DST, bypass_dst, CB_NODE_SRC, old_return.jump);
        auto final_jump = old_return;
        final_jump.local = bypass_dst;
        bypass.push_back(final_jump);
    }
    bypass.insert(bypass.end(), tail.begin(), tail.end());

    const auto entry = mesh.jump(requester, relay, output_local, requester_dst, 0, true);
    const auto approach = mesh.jump(relay, departure, requester_dst, requester_dst);
    mesh.arc(departure, CB_NODE_DST, requester_dst, CB_NODE_SRC, paired_jump.jump);
    auto last = paired_jump;
    last.local = requester_dst;
    Route requested{mesh.pin(requester, output_local, true), entry, approach};
    if (cuts_joint)
        mesh.ground(requested, departure, requester_dst, input_local, joint);
    else if (typed_landing)
    {
        Wire edge;
        edge.type = Wire::WIRE_ROUTE_EDGE;
        edge.from = edge.to = departure;
        edge.from_node_type = CB_NODE_DST;
        edge.from_node = requester_dst;
        edge.to_node_type = CB_NODE_SRC;
        edge.to_node = last.jump;
        requested.push_back(edge);
        edge.to = contested;
        edge.from_node_type = CB_NODE_SRC;
        edge.from_node = last.jump;
        edge.to_node_type = CB_NODE_DST;
        edge.to_node = last.dst;
        requested.push_back(edge);
    }
    else
        requested.push_back(last);
    if (!cuts_joint)
        mesh.ground(requested, contested, contested_dst);
    fillTilePinEndpoint(requested.front(), *request.from, request.from_port, TILE_PIN_OUTPUT);
    fillTilePinEndpoint(requested.back(), *request.to, request.to_port, TILE_PIN_INPUT);
    mesh.finalize();
    mesh.store(incumbent, original);
    mesh.audit();

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.moving_trunks_stage = !cuts_joint;
    router.fanout_stage = context == TransitReturnContext::nested_trunk;
    router.route_progress_stage = router.fanout_stage ? FANOUT_STAGE_INDEX : MOVING_TRUNKS_STAGE_INDEX;
    if (cuts_joint)
    {
        router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
        router.moving_focus_inst = request.to;
        router.moving_input_cells.insert(request.to);
    }
    const auto cuts = cuts_joint ? std::vector<RouteCutNode>{{departure, CB_NODE_JOINT, joint}}
        : std::vector<RouteCutNode>{{departure, CB_NODE_SRC, paired_jump.jump},
                                    {contested, CB_NODE_DST, paired_jump.dst}};
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    auto &target = mesh.tile(requested_input);
    const pnr::LandingTerminalPath landing{cuts_joint ? requester_dst : contested_dst,
                                               cuts_joint ? joint : -1, -1};
    NodeMask arrivals;
    arrivals.setBit(landing.dst);
    bool endpoint_move_tried = true;
    // Require the JOINT detour to remain available after an earlier relocation attempt.
    // Called for the read-only cut preview and the synchronous replacement.
    const auto ground = [&](std::vector<RouteCutNode> *preview)
    {
        return router.preemptLandingTerminal(target, input_local, arrivals, {}, request,
            landing, preview, true, requested, cuts_joint ? nullptr : &cuts.front(), nullptr,
            cuts_joint ? &endpoint_move_tried : nullptr).dst == landing.dst;
    };
    auto released = previewNetRouteCut(*incumbent.net, 0, cuts);
    if (typed_landing)
        require(ground(&released), "Landing did not preview the requested cut");
    const RouteReplacementBudget budget(240);
    const auto before = work(Engine::preemption_replacement);
    const bool replaced = pnr::commitPreparedRouteWithPreemption(requested, released, [&]
    {
        return typed_landing ? ground(nullptr) : router.replacePreemptedRoutes(request, cuts, requested);
    });
    require(replaced == has_return, has_return ? "single transit did not rejoin its retained tail"
                                             : "unproved return displaced a completed route");
    if (no_departure)
        require(work(Engine::preemption_replacement) - before <= 32,
                "the return traced a dense reverse component without a free departure");
    if (replaced)
    {
        require(work(Engine::preemption_replacement) - before <= 32,
                "replacement search rediscovered the intact downstream route");
        expectPath(mesh.route(incumbent), bypass);
        auto &retained_arrival = mesh.tile(departure);
        require(retained_arrival.cb.dst_busy.nodes.testBit(departure_dst) &&
                    !findNetOwnersByNode(retained_arrival, CB_NODE_DST, departure_dst).empty(),
                "the incumbent lost its retained arrival when the old compact departure was replaced");
        request.to->wires.push_back(std::move(requested));
        const size_t binding = attachNetRoute(*request.net, *request.to, 0, request.from, request.to,
                                              request.from_port, request.to_port, request.net_name);
        registerNetRouteTiles(*request.net, request.to->wires.front(), binding);
    }
    else
        expectPath(mesh.route(incumbent), original);
    mesh.audit();
    active.finish(replaced);
}

// Exercise bounded transit replacements in trunk and destination moves and preserve unproved incumbents.
// Called by runRoutingEngineRegression() for 5.20_preemption_rejoins_single_transit_tail.
void case520()
{
    checkTransitReturn(true, false);
    checkTransitReturn(false, false);
    checkTransitReturn(true, true);
    checkTransitReturn(false, true);
    checkTransitReturn(true, false, TransitReturnContext::nested_trunk);
    checkTransitReturn(true, true, TransitReturnContext::nested_trunk);
    checkTransitReturn(false, false, TransitReturnContext::moving_trunks, true);
    checkTransitReturn(true, true, TransitReturnContext::held_destination_joint);
    checkTransitReturn(false, true, TransitReturnContext::held_destination_joint);
}

} // namespace routing_engines
