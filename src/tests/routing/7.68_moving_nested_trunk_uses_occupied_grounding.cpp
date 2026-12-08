#include "Mesh.h"
#include "RouteMoving.h"

#include <array>

namespace routing_engines
{

static void checkRetainedGrounding(bool seven_tiles)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(24, 12);
    constexpr Coord driver{3, 6}, anchor{7, 7}, sink{14, 8};
    constexpr Coord first_relay{10, 7}, last_relay{12, 9};
    constexpr Coord owner_source{10, 5}, owner_anchor{11, 5}, bypass{13, 6};
    constexpr int terminal = 70, owner_first = 75, owner_terminal = 76, replacement_terminal = 77;
    constexpr int first_joint = 60, last_joint = 61;
    auto task = connection(mesh, driver, sink);
    task.from->outline.fixed = task.to->outline.fixed = true;

    const auto ground_through_pair = [&](Route &route, int dst, int local)
    {
        mesh.arc(sink, CB_NODE_DST, dst, CB_NODE_JOINT, first_joint);
        mesh.arc(sink, CB_NODE_JOINT, first_joint, CB_NODE_JOINT, last_joint);
        mesh.arc(sink, CB_NODE_JOINT, last_joint, CB_NODE_LOCAL, local);
        Wire wire;
        wire.from = wire.to = sink;
        wire.local = dst;
        wire.joint = last_joint;
        wire.joint2 = first_joint;
        wire.pos = ROUTE_POS_TRANSIT;
        route.push_back(wire);
        route.push_back(mesh.pin(sink, local, false));
    };
    // Connect a distinct arrival and input LOCAL through the same two JOINTs.
    // Called to build the incumbent Grounding and the requester's competing suffix.

    const auto takeoff = mesh.jump(driver, anchor, output_local, landing_node, 0, true);
    Wire departure;
    departure.type = Wire::WIRE_ROUTE_EDGE;
    departure.from = departure.to = driver;
    departure.from_node_type = CB_NODE_LOCAL;
    departure.from_node = output_local;
    departure.to_node_type = CB_NODE_SRC;
    departure.to_node = takeoff.jump;
    Wire arrival = departure;
    arrival.to = anchor;
    arrival.from_node_type = CB_NODE_SRC;
    arrival.from_node = takeoff.jump;
    arrival.to_node_type = CB_NODE_DST;
    arrival.to_node = landing_node;
    arrival.owns_from = false;
    const Route prefix{mesh.pin(driver, output_local, true), departure, arrival};
    Route expected = prefix;
    if (seven_tiles)
    {
        constexpr Coord near_relay{13, 7}, far_relay{19, 7}, corridor_edge{21, 7}, return_tile{21, 8};
        expected.push_back(mesh.jump(anchor, near_relay, landing_node));
        expected.push_back(mesh.jump(near_relay, far_relay, landing_node));
        expected.push_back(mesh.jump(far_relay, corridor_edge, landing_node));
        expected.push_back(mesh.jump(corridor_edge, return_tile, landing_node));
        expected.push_back(mesh.jump(return_tile, sink, landing_node, terminal));
    }
    else
    {
        expected.push_back(mesh.jump(anchor, first_relay, landing_node));
        expected.push_back(mesh.jump(first_relay, last_relay, landing_node));
        expected.push_back(mesh.jump(last_relay, sink, landing_node, terminal));

        // The first angle-ranked arrival can reach the same retained DST by a long detour.
        constexpr std::array<Coord, 18> detour{{
            {7, 6}, {8, 6}, {9, 6}, {10, 6}, {11, 6}, {12, 6}, {13, 6},
            {14, 6}, {14, 5}, {15, 5}, {16, 5}, {16, 6}, {16, 7}, {15, 7},
            {14, 7}, {13, 7}, {13, 8}, sink}};
        auto departure = anchor;
        for (const auto landing : detour)
        {
            mesh.jump(departure, landing, landing_node, landing == sink ? terminal : landing_node);
            departure = landing;
        }
    }
    ground_through_pair(expected, terminal, input_local);

    auto &owner = mesh.cell(owner_source, "owner_source", {{"O", true}});
    auto &load = mesh.cell(sink, "owner_sink", {{"I1", false}});
    auto &signal = mesh.net(owner, "O", load, "I1", "incumbent");
    auto incumbent = mesh.task(signal, owner, load, "I1");
    Route original{mesh.pin(owner_source, output_local, true),
        mesh.jump(owner_source, owner_anchor, output_local, owner_first, 1, true),
        mesh.jump(owner_anchor, sink, owner_first, owner_terminal, 1)};
    ground_through_pair(original, owner_terminal, secondary_local);
    Route replacement{original[0], original[1],
        mesh.jump(owner_anchor, bypass, owner_first, replacement_terminal, 2),
        mesh.jump(bypass, sink, replacement_terminal, replacement_terminal, 2)};
    mesh.ground(replacement, sink, replacement_terminal, secondary_local);
    mesh.finalize();
    const size_t binding = mesh.store(task, prefix);
    mesh.store(incumbent, original);
    require(movingConnectedPrefixSize(task.net->routes[binding]) == prefix.size(),
            "fixture must start at the leased DST of a connected prefix");

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.route_preemption_enabled = router.fanout_preemption_enabled = true;
    auto enclosing = task;
    enclosing.net_name = "enclosing_move";
    pnr::RouteDesign::ActiveRouteRequest move(router, enclosing, true);
    pnr::RouteDesign::ActiveRouteRequest request(router, task, true);
    require(request.finish(traceMovingConnection(router, task)),
            "a nested trunk skipped the occupied Grounding reachable from its retained DST");
    require(move.finish(true), "the enclosing move did not finish both routes");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(incumbent), replacement);
    require(router.route_stats.preempt_success == 1 && router.pending_route_todo.empty(),
            "the occupied Grounding must replace its owner in the requesting call");
    mesh.audit();
}
// Find the short retained suffix through occupied Grounding and replace its owner.
// Called by case768() with the three-JUMP suffix and the seven-Tile detour.

void case768()
{
    checkRetainedGrounding(false);
    checkRetainedGrounding(true);
}
// Test occupied Grounding with ordinary and seven-Tile retained approaches.
// Called by runRoutingEngineRegression() for 7.68_moving_nested_trunk_uses_occupied_grounding.

} // namespace routing_engines
