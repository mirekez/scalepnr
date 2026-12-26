#include "Mesh.h"
#include "RouteMoving.h"

#include <array>

namespace routing_engines
{

static void checkRetainedLanding(bool seven_tiles)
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
    // Called to build the incumbent Landing and the requester's competing suffix.

    const auto takeoff = mesh.jump(driver, anchor, output_local, anchor_node, 0, true);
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
    arrival.to_node = anchor_node;
    arrival.owns_from = false;
    const Route prefix{mesh.pin(driver, output_local, true), departure, arrival};
    Route expected = prefix;
    if (seven_tiles)
    {
        constexpr Coord near_relay{13, 7}, far_relay{19, 7}, corridor_edge{21, 7}, return_tile{21, 8};
        expected.push_back(mesh.jump(anchor, near_relay, anchor_node));
        expected.push_back(mesh.jump(near_relay, far_relay, anchor_node));
        expected.push_back(mesh.jump(far_relay, corridor_edge, anchor_node));
        expected.push_back(mesh.jump(corridor_edge, return_tile, anchor_node));
        expected.push_back(mesh.jump(return_tile, sink, anchor_node, terminal));
    }
    else
    {
        expected.push_back(mesh.jump(anchor, first_relay, anchor_node));
        expected.push_back(mesh.jump(first_relay, last_relay, anchor_node));
        expected.push_back(mesh.jump(last_relay, sink, anchor_node, terminal));

        // The first angle-ranked arrival can reach the same retained DST by a long detour.
        constexpr std::array<Coord, 18> detour{{
            {7, 6}, {8, 6}, {9, 6}, {10, 6}, {11, 6}, {12, 6}, {13, 6},
            {14, 6}, {14, 5}, {15, 5}, {16, 5}, {16, 6}, {16, 7}, {15, 7},
            {14, 7}, {13, 7}, {13, 8}, sink}};
        auto departure = anchor;
        for (const auto anchor : detour)
        {
            mesh.jump(departure, anchor, anchor_node, anchor == sink ? terminal : anchor_node);
            departure = anchor;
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
    Route replacement{original[0], original[1], original[2],
        mesh.jump(sink, bypass, owner_terminal, replacement_terminal, 2),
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
            "a nested trunk skipped the occupied Landing reachable from its retained DST");
    require(move.finish(true), "the enclosing move did not finish both routes");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(incumbent), replacement);
    require(router.route_stats.preempt_success == 1 && router.pending_route_todo.empty(),
            "the occupied Landing must replace its owner in the requesting call");
    mesh.audit();
}
// Find the short retained suffix through occupied Landing and replace its owner.
// Called by case768() with the three-JUMP suffix and the seven-Tile detour.

static void checkMappedTakeoffWithoutRetainedBranch()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(32, 16);
    constexpr Coord driver{3, 5}, sink{25, 8};
    constexpr Coord owner_driver{24, 10}, fork{26, 11}, owner_sink{27, 12}, sibling_sink{29, 11};
    constexpr int joint = 60, owner_arrival = 72, owner_input = 73, free_ingress = 75;
    auto task = connection(mesh, driver, sink);
    task.from->outline.fixed = task.to->outline.fixed = true;
    Route expected{mesh.pin(driver, output_local, true),
                   mesh.jump(driver, {9, 5}, output_local, anchor_node, 0, true),
                   mesh.jump({9, 5}, {15, 6}, anchor_node),
                   mesh.jump({15, 6}, {20, 8}, anchor_node),
                   mesh.jump({20, 8}, sink, anchor_node)};
    mesh.ground(expected, sink, anchor_node, input_local, joint);
    mesh.jump({25, 9}, sink, free_ingress, free_ingress);
    mesh.arc(sink, CB_NODE_DST, free_ingress, CB_NODE_LOCAL, input_local);

    auto &owner = mesh.cell(owner_driver, "owner", {{"O", true}});
    auto &load = mesh.cell(owner_sink, "owner_sink", {{"I0", false}});
    auto &other_load = mesh.cell(sibling_sink, "owner_sibling", {{"I0", false}});
    auto &signal = mesh.net(owner, "O", load, "I0", "incumbent");
    mesh.net(owner, "O", other_load, "I0", "incumbent");
    auto incumbent = mesh.task(signal, owner, load);
    auto sibling = mesh.task(signal, owner, other_load);
    Route previous{mesh.pin(owner_driver, output_local, true),
                   mesh.jump(owner_driver, sink, output_local, owner_arrival, 7, true),
                   mesh.jump(sink, fork, owner_arrival, owner_input, 7, false, joint)};
    Route bypass{previous[0], previous[1],
                 mesh.jump(sink, fork, owner_arrival, owner_input, 8)};
    fillTilePinEndpoint(previous.front(), owner, "O", TILE_PIN_OUTPUT);
    Route shared = previous;
    for (auto &wire : shared)
    {
        wire.shared = true;
        wire.owns_anchor = false;
    }
    Route sibling_bypass = bypass;
    const auto last = mesh.jump(fork, owner_sink, owner_input, owner_input);
    const auto other_last = mesh.jump(fork, sibling_sink, owner_input, owner_input);
    previous.push_back(last);
    bypass.push_back(last);
    Route sibling_suffix{other_last};
    sibling_suffix.front().pos = ROUTE_POS_FORK;
    sibling_suffix.front().owns_dst = false;
    sibling_bypass.push_back(other_last);
    mesh.ground(previous, owner_sink, owner_input);
    mesh.ground(bypass, owner_sink, owner_input);
    mesh.ground(sibling_suffix, sibling_sink, owner_input);
    mesh.ground(sibling_bypass, sibling_sink, owner_input);
    mesh.finalize();
    mesh.store(incumbent, previous);
    require(pnr::commitPreparedRoute(sibling_suffix), "could not lease the sibling's private suffix");
    fillTilePinEndpoint(sibling_suffix.back(), other_load, "I0", TILE_PIN_INPUT);
    shared.insert(shared.end(), sibling_suffix.begin(), sibling_suffix.end());
    other_load.wires.push_back(std::move(shared));
    const size_t binding = fpga::attachNetRoute(signal, other_load, 0, &owner, &other_load,
                                               "O", "I0", sibling.net_name);
    fpga::registerNetRouteTiles(signal, other_load.wires[0], binding);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest request(router, task, true);
    const auto before = work(Engine::moving_trunk);
    require(traceMovingConnection(router, task, true, MovingForwardProbe::protected_endpoint),
            "the held trunk ignored occupied Landing reachable from its mapped output");
    require(work(Engine::moving_trunk) - before <= full_search_states_per_hop / 4,
            "the occupied Landing proof exceeded the reserved Takeoff work");
    require(task.from->coord == driver && task.to->coord == sink,
            "the occupied Landing proof changed a held placement");
    require(request.finish(true), "the protected input did not keep its binding");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(incumbent), bypass);
    expectPath(mesh.route(sibling), sibling_bypass);
    require(router.route_stats.preempt_success == 2 && router.pending_route_todo.empty(),
            "Moving must reconnect both branches before leasing their JOINT");
    mesh.audit();
}
// Connect a protected trunk through a JOINT after proving both incumbent replacements.
// Called by case768() with a fixed input and no surviving branch.

void case768()
{
    checkRetainedLanding(false);
    checkRetainedLanding(true);
    checkMappedTakeoffWithoutRetainedBranch();
}
// Test occupied Landing from retained arrivals and a mapped output with no retained branch.
// Called by runRoutingEngineRegression() for 7.68_moving_nested_trunk_uses_occupied_landing.

} // namespace routing_engines
