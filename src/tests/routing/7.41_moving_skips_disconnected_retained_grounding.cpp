#include "Mesh.h"

#include <algorithm>
#include <array>
#include <optional>

namespace routing_engines
{
namespace
{

enum class RemoteApproach { none, jump, local, local_with_jump };

void checkRetainedGrounding(bool occupied_approach, bool compact_component = false,
                            RemoteApproach remote = RemoteApproach::none)
{
    using namespace fpga;
    Mesh mesh(remote == RemoteApproach::none ? 10 : 30, 10);
    constexpr Coord driver{0, 4}, branch{2, 4}, sibling{2, 2}, sink{9, 4};
    constexpr Coord landing_approach{8, 4}, isolated_approach{9, 5};
    constexpr int first_joint = 36, relay_local = 70, second_joint = 37;
    constexpr int alternate_landing = 33, compact_landing = 34;
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    request.from->outline.fixed = request.to->outline.fixed = true;
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, branch, sibling});

    const auto isolated_entry = mesh.jump(isolated_approach, sink, output_local, landing_node, 1, true);
    mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_JOINT, first_joint);
    mesh.arc(sink, CB_NODE_JOINT, first_joint, CB_NODE_LOCAL, relay_local);
    mesh.arc(sink, CB_NODE_LOCAL, relay_local, CB_NODE_JOINT, second_joint);
    mesh.arc(sink, CB_NODE_JOINT, second_joint, CB_NODE_LOCAL, input_local);
    if (compact_component)
        for (int joint = 100; joint < 400; ++joint)
        {
            mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_JOINT, joint);
            mesh.arc(sink, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);
        }
    if (remote == RemoteApproach::jump)
    {
        constexpr Coord beyond_bounds{27, 5};
        constexpr int remote_arrival = 77;
        mesh.jump({15, 5}, isolated_approach, remote_arrival, remote_arrival);
        mesh.jump({21, 5}, {15, 5}, remote_arrival, remote_arrival);
        const auto long_approach = mesh.jump(beyond_bounds, {21, 5}, remote_arrival, remote_arrival);
        mesh.arc(isolated_approach, CB_NODE_DST, remote_arrival, CB_NODE_SRC, isolated_entry.jump);
        for (int joint = 100; joint < 2500; ++joint)
            mesh.arc(beyond_bounds, CB_NODE_JOINT, joint, CB_NODE_SRC, long_approach.jump);
    }
    if (remote == RemoteApproach::local || remote == RemoteApproach::local_with_jump)
    {
        constexpr Coord beyond_bounds{27, 5};
        constexpr int remote_local_node = 191;
        CBType::ResolvedLocal link{};
        link.delta = sink - beyond_bounds;
        link.target_cb_type_id = mesh.tile(sink).cb_type->type_id;
        link.target_node_type = CB_NODE_LOCAL;
        link.target_nodes.setBit(input_local);
        mesh.tile(beyond_bounds).cb_type->local_by_local[remote_local_node].push_back(link);
        if (remote == RemoteApproach::local_with_jump)
        {
            const auto entry = mesh.jump({26, 5}, beyond_bounds, output_local, landing_node, 0, true);
            mesh.arc(beyond_bounds, CB_NODE_DST, entry.dst, CB_NODE_LOCAL, remote_local_node);
        }
    }

    std::optional<Transit> transit;
    Route proposed{trunk[0], trunk[1]};
    if (occupied_approach)
    {
        proposed.push_back(mesh.jump(branch, landing_approach, landing_node));
        proposed.push_back(mesh.jump(landing_approach, sink, landing_node, compact_landing));
        transit = occupyJump(mesh, proposed.back(), true);
        mesh.ground(proposed, sink, compact_landing);
    }
    else
    {
        constexpr std::array corridor{
            Coord{3, 4}, Coord{4, 4}, Coord{5, 4}, Coord{6, 4}, Coord{7, 4},
            Coord{7, 5}, Coord{6, 5}, Coord{5, 5}, Coord{4, 5}, Coord{3, 5},
            Coord{3, 6}, Coord{4, 6}, Coord{5, 6}, Coord{6, 6}, Coord{7, 6},
            Coord{7, 7}, Coord{6, 7}, Coord{5, 7},
        };
        mesh.jump(branch, corridor.front(), landing_node);
        mesh.jump(branch, corridor.front(), landing_node, alternate_landing, 1);
        mesh.jump(driver, corridor.front(), output_local, alternate_landing, 2, true);
        for (size_t index = 1; index < corridor.size(); ++index)
            for (int dst : {landing_node, alternate_landing})
            {
                mesh.jump(corridor[index - 1], corridor[index], dst);
                mesh.jump(corridor[index - 1], corridor[index], dst, alternate_landing, 1);
            }
    }
    mesh.finalize();
    mesh.store(trunk_task, trunk);
    if (transit)
    {
        const auto &entry = proposed[3];
        require(!mesh.tile(entry.from).cb.src_busy.nodes.testBit(entry.jump) &&
                    mesh.tile(entry.to).cb.dst_busy.nodes.testBit(entry.dst) &&
                    entry.jump != transit->original[3].jump,
                "the fixture must reach the owner's occupied DST through a distinct free SRC");
    }

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    const auto before = work(Engine::moving_destination);
    const auto before_grounding = work(Engine::backward_join);
    pnr::RouteDesign::ActiveRouteRequest repair(router, request, true);
    const bool routed = repair.finish(pnr::route_detail::traceMovingConnection(router, request));
    const bool skipped = std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_SKIP phase=retained_tree reason=disconnected_grounding");
    });
    if (occupied_approach)
        require(routed && skipped, "Moving did not skip free tracing before proving the occupied Grounding");
    else if (remote == RemoteApproach::local_with_jump)
    {
        require(!routed && !skipped, "the precheck discarded a physical arrival behind a remote LOCAL");
        require(std::ranges::none_of(router.failure_decisions, [](const auto &event)
        {
            return event.contains("CONNECTION_BEGIN phase=source_exit");
        }), "the Forward Takeoff traced after its in-bounds component was exhausted");
        require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
        {
            return event.contains("CONNECTION_END phase=source_backward");
        }), "the Forward disconnection also suppressed the backward Takeoff");
    }
    else
        require(!routed && skipped, compact_component ?
            "the retained trace did not skip the disconnected compact Grounding component" :
            remote == RemoteApproach::local ?
                "the retained trace did not check the disconnected dedicated LOCAL" :
                "the retained trace did not skip the disconnected typed Grounding component");
    if (transit)
    {
        expectPath(mesh.route(request), proposed);
        expectPath(mesh.route(transit->task), transit->bypass);
        expectPath(mesh.route(request), proposed);
    }
    else if (remote != RemoteApproach::local_with_jump)
    {
        require(work(Engine::moving_destination) - before < 100 &&
                    request.net->findRouteBinding(request.from, request.to, request.from_port,
                                                  request.to_port, request.net_name).index >=
                        request.net->routes.size(),
                "Moving traced the disconnected two-lane corridor from a branch or the driver");
        const auto grounding_work = work(Engine::backward_join) - before_grounding;
        const size_t grounding_limit = remote == RemoteApproach::jump ? 3000 : 1200;
        require(grounding_work < grounding_limit, "the driver retraced disconnected Grounding through " +
                                      std::to_string(grounding_work) + " states");
    }
    expectPath(mesh.route(trunk_task), trunk);
    require(router.route_stats.preempt_success == static_cast<size_t>(occupied_approach),
            "Moving did not preserve the expected Grounding and Repair ownership");
    mesh.audit();
}
// Check disconnected Grounding and keep remote LOCAL ingress available to the backward search.
// Called by case741() for typed and compact disconnections and a Grounding preemption.

void checkPackedGroundingReservation(bool reserve_joint)
{
    using namespace fpga;
    Mesh mesh(10, 10);
    constexpr Coord driver{0, 4}, branch{2, 4}, sibling{2, 2}, sink{9, 4};
    constexpr Coord approach{6, 4}, other_driver{9, 5};
    constexpr int arrival = 55, other_arrival = 56;
    constexpr int reserved_joint = 23, middle_joint = 9, input_joint = 63;
    auto &source = mesh.cell(driver, "reservation_driver", {{"O", true}});
    auto &stable = mesh.cell(sibling, "reservation_sibling", {{"I0", false}});
    auto &target = mesh.cell(sink, "reservation_sink", {{"I0", false}, {"I1", false}}, true);
    auto &neighbor = mesh.cell(other_driver, "other_driver", {{"O", true}});
    source.outline.fixed = target.outline.fixed = true;
    auto &net = mesh.net(source, "O", stable, "I0", "request");
    mesh.net(source, "O", target, "I0", "request");
    if (reserve_joint)
        mesh.net(neighbor, "O", target, "I1", "other_input");
    const auto trunk_task = mesh.task(net, source, stable);
    auto request = mesh.task(net, source, target);
    request.fanout = true;
    const auto trunk = mesh.line({driver, branch, sibling});
    const auto branch_exit = mesh.jump(branch, approach, landing_node);
    const auto sink_arrival = mesh.jump(approach, sink, landing_node, arrival);
    mesh.jump(other_driver, sink, output_local, other_arrival, 0, true);
    mesh.arc(sink, CB_NODE_DST, other_arrival, CB_NODE_JOINT, reserved_joint);
    mesh.arc(sink, CB_NODE_DST, arrival, CB_NODE_JOINT, reserved_joint);
    mesh.arc(sink, CB_NODE_JOINT, reserved_joint, CB_NODE_LOCAL, secondary_local);
    mesh.arc(sink, CB_NODE_JOINT, reserved_joint, CB_NODE_JOINT, middle_joint);
    mesh.arc(sink, CB_NODE_JOINT, middle_joint, CB_NODE_JOINT, input_joint);
    mesh.arc(sink, CB_NODE_JOINT, input_joint, CB_NODE_LOCAL, input_local);
    mesh.finalize();
    mesh.store(trunk_task, trunk);

    auto &tile = mesh.tile(sink);
    require(packedInputJointReservations(tile, &target, "I0").testBit(reserved_joint) == reserve_joint &&
                !tile.cb.joint_busy.nodes.testBit(reserved_joint),
            "the foreign Grounding JOINT must be reserved without being leased");
    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const bool routed = active.finish(pnr::route_detail::traceMovingConnection(router, request, true,
        pnr::route_detail::MovingForwardProbe::before_endpoint_relocation));
    const bool skipped = std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_SKIP phase=retained_tree reason=disconnected_grounding");
    });
    require(routed == !reserve_joint, "the retained route must respect the foreign reservation");
    require(skipped == reserve_joint, "the Grounding component followed another input's reserved JOINT");
    if (routed)
        expectPath(mesh.route(request), {trunk[0], trunk[1], branch_exit, sink_arrival,
                                         mesh.pin(sink, input_local, false)});
    expectPath(mesh.route(trunk_task), trunk);
    mesh.audit();
}
// Compare a free typed Grounding to the same path with a packed reservation on its first JOINT.
// Called by case741() for both reservation states.

void checkSeparateDriverGrounding(bool occupied_exit = false)
{
    Mesh mesh(10, 10);
    constexpr Coord driver{2, 4}, branch{6, 4}, sibling{6, 2}, sink{9, 4}, turn{7, 4};
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "loop_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, branch, sibling});

    int before_turn = landing_node;
    for (int lane = 0; lane < 4; ++lane)
    {
        mesh.jump(branch, turn, before_turn, 70 + lane, lane);
        mesh.jump(turn, branch, 70 + lane, 74 + lane, lane);
        before_turn = 74 + lane;
    }
    mesh.jump(branch, {8, 4}, before_turn);
    mesh.jump({8, 4}, sink, landing_node);
    Route terminal;
    mesh.ground(terminal, sink, landing_node);

    constexpr int lanes = 8, decoy = 80;
    std::optional<Transit> victim;
    for (int lane = 0; lane < lanes; ++lane)
    {
        const auto takeoff = mesh.jump(driver, {3, 5}, output_local, decoy + lane, lane, true);
        if (occupied_exit && lane == 0)
            victim = occupyJump(mesh, takeoff);
        for (int x = 3; x < 8; ++x)
            for (int incoming = 0; incoming < lanes; ++incoming)
                mesh.jump({x, 5}, {x + 1, 5}, decoy + incoming, decoy + lane, lane);
    }
    mesh.finalize();
    mesh.store(trunk_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_preemption_enabled = occupied_exit;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const auto before = work(Engine::backward_join);
    using pnr::route_detail::MovingForwardProbe;
    require(!active.finish(pnr::route_detail::traceMovingConnection(router, request, true,
                    MovingForwardProbe::before_endpoint_relocation)),
            "the branch route exceeded the per-Tile visit limit");
    const bool skipped_driver = std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_SKIP phase=source_exit reason=disconnected_grounding");
    });
    require(skipped_driver, "a retained DST made the disconnected driver eligible for a deep trace");
    require(work(Engine::backward_join) - before < 1000,
            "the disconnected driver still spent its deep Grounding budget");
    if (victim)
    {
        require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
        {
            return event.contains("phase=occupied_takeoff reason=disconnected_arrival");
        }), "the occupied driver Takeoff traced the disconnected arrival");
        expectPath(mesh.route(victim->task), victim->original);
    }
    expectPath(mesh.route(trunk_task), trunk);
    mesh.audit();
}
// Check an input that can see a retained DST without having any free path to its driver LOCAL.
// Called by case741() with a free and an occupied driver exit to the disconnected corridor.
// The loops form distinct physical visits and multi-lane detours through Tiles.

static void checkSeparateDriverWiderGrounding()
{
    using namespace pnr::route_detail;
    Mesh mesh(20, 10);
    constexpr Coord driver{4, 4}, sibling{6, 2}, sink{11, 4}, turn{17, 4};
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto retained = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, sibling});
    const auto wider = mesh.line({driver, turn, sink});
    mesh.finalize();
    mesh.store(retained, trunk);
    auto &router = mesh.router;
    router.moving_stage = true;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    require(active.finish(traceMovingConnection(router, request, true,
                                                MovingForwardProbe::before_endpoint_relocation)),
            "the backward Takeoff missed the six-Tile overshoot");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_SKIP phase=source_exit reason=disconnected_grounding");
    }), "the free Forward component included a JUMP outside its corridor");
    expectPath(mesh.route(request), wider);
    expectPath(mesh.route(retained), trunk);
    mesh.audit();
}
// Exclude a six-Tile overshoot from the placed Forward component and keep its wider backward route.
// Called by case741() for the separate driver Takeoff.

void checkRetainedGroundingJumpBounds(int turn_x, bool expect_connection)
{
    Mesh mesh(10, 10);
    constexpr Coord driver{4, 2}, branch{8, 2}, sibling{8, 1}, relay{1, 5}, sink{1, 6};
    const Coord turn{turn_x, 6};
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "turn_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, branch, sibling});
    Route expected{trunk[0], trunk[1], mesh.jump(branch, relay, landing_node, 70),
                   mesh.jump(relay, turn, 70, 71), mesh.jump(turn, sink, 71, 72)};
    mesh.ground(expected, sink, 72);
    mesh.finalize();
    mesh.store(trunk_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    using pnr::route_detail::MovingForwardProbe;
    const bool connected = active.finish(pnr::route_detail::traceMovingConnection(router, request, true,
                                           MovingForwardProbe::before_endpoint_relocation));
    require(connected == expect_connection, "the placed route used an incompatible JUMP overshoot");
    const bool skipped_retained = std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_SKIP phase=retained_tree reason=disconnected_grounding");
    });
    require(skipped_retained == !expect_connection,
            "the retained Grounding proof ignored the JUMP's own overshoot");
    if (connected)
        expectPath(mesh.route(request), expected);
    expectPath(mesh.route(trunk_task), trunk);
    mesh.audit();
}
// Check a JUMP away from the sink while it stays inside the overall branch rectangle.
// Called by case741() with both an excessive and a permitted turn.

void checkWiderOccupiedGrounding(bool connected)
{
    using namespace fpga;
    Mesh mesh(10, 10);
    constexpr Coord driver{0, 5}, branch{1, 5}, sibling{1, 6}, sink{1, 4}, owner_driver{1, 3};
    constexpr std::array corridor{Coord{3, 6}, Coord{4, 6}, Coord{5, 6}, Coord{6, 6},
                                  Coord{7, 6}, Coord{7, 5}, Coord{7, 4}};
    constexpr int lanes = 8, arrival = 80, terminal_dst = 30, shared_joint = 63;
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &load = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*request.from, "O", load, "I0", "request");
    const auto sibling_task = mesh.task(*request.net, *request.from, load);
    const auto trunk = mesh.line({driver, branch, sibling});
    Route expected;
    if (connected)
    {
        constexpr int shortcut_dst = 88;
        expected = {trunk[0], trunk[1], mesh.jump(branch, corridor.front(), landing_node, arrival),
                    mesh.jump(corridor.front(), corridor.back(), arrival, shortcut_dst, lanes),
                    mesh.jump(corridor.back(), sink, shortcut_dst, terminal_dst)};
        mesh.ground(expected, sink, terminal_dst, input_local, shared_joint);
    }
    for (size_t i = 1; i < corridor.size(); ++i)
        for (int previous = 0; previous < lanes; ++previous)
            for (int lane = 0; lane < lanes; ++lane)
                mesh.jump(corridor[i - 1], corridor[i], arrival + previous, arrival + lane, lane);
    for (int lane = 0; lane < lanes; ++lane)
        mesh.jump(corridor.back(), sink, arrival + lane, terminal_dst);
    mesh.arc(sink, CB_NODE_DST, terminal_dst, CB_NODE_JOINT, shared_joint);
    mesh.arc(sink, CB_NODE_JOINT, shared_joint, CB_NODE_LOCAL, input_local);

    auto &owner_from = mesh.cell(owner_driver, "grounding_owner", {{"O", true}});
    auto &owner_to = mesh.cell(sink, "grounding_sink", {{"I1", false}});
    auto &incumbent = mesh.net(owner_from, "O", owner_to, "I1", "grounding_owner");
    const auto owner = mesh.task(incumbent, owner_from, owner_to, "I1");
    Route original{mesh.pin(owner_driver, output_local, true),
                   mesh.jump(owner_driver, sink, output_local, 71, 0, true)};
    mesh.ground(original, sink, 71, secondary_local, shared_joint);
    Route bypass{original.front(), mesh.jump(owner_driver, sink, output_local, 72, 1, true)};
    mesh.ground(bypass, sink, 72, secondary_local);
    mesh.finalize();
    mesh.store(owner, original);
    mesh.store(sibling_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const auto before = work(Engine::backward_join);
    const bool routed = active.finish(pnr::route_detail::traceMovingConnection(router, request, true,
        pnr::route_detail::MovingForwardProbe::before_endpoint_relocation));
    require(routed == connected, "the wider occupied Grounding reachability result was incorrect");
    if (!connected)
    {
        const auto expanded = work(Engine::backward_join) - before;
        require(expanded < 600, "the disconnected wider Grounding spent " +
                               std::to_string(expanded) + " reverse states");
    }
    if (connected)
        expectPath(mesh.route(request), expected);
    expectPath(mesh.route(owner), connected ? bypass : original);
    expectPath(mesh.route(sibling_task), trunk);
    mesh.audit();
}
// Check the wider occupied Grounding with a dense disconnected corridor and its connected control.
// Called by case741().

void checkLaterOccupiedGrounding(bool protected_first)
{
    using namespace fpga;
    Mesh mesh(10, 10);
    constexpr Coord driver{0, 4}, branch{2, 4}, sibling{2, 3}, sink{8, 4}, owner_driver{8, 3};
    constexpr int decoy = 30, connected = 45, shared_joint = 63, first_lane = 80, lanes = 8;
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &load = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*request.from, "O", load, "I0", "request");
    const auto sibling_task = mesh.task(*request.net, *request.from, load);
    const auto trunk = mesh.line({driver, branch, sibling});
    Route expected{trunk[0], trunk[1], mesh.jump(branch, {4, 4}, landing_node),
                   mesh.jump({4, 4}, {6, 4}, landing_node),
                   mesh.jump({6, 4}, sink, landing_node, connected)};
    mesh.ground(expected, sink, connected, input_local, shared_joint);

    constexpr std::array corridor{Coord{3, 5}, Coord{4, 5}, Coord{5, 5}, Coord{6, 5},
        Coord{7, 5}, Coord{8, 5}, Coord{9, 5}, Coord{9, 4}};
    for (size_t step = 1; step < corridor.size(); ++step)
        for (int lane = 0; lane < lanes; ++lane)
        {
            const auto exit = mesh.jump(corridor[step - 1], corridor[step], first_lane, first_lane + lane, lane);
            for (int in = 1; in < lanes; ++in)
                mesh.arc(corridor[step - 1], CB_NODE_DST, first_lane + in, CB_NODE_SRC, exit.jump);
        }
    const auto exit = mesh.jump(corridor.back(), sink, first_lane, decoy);
    for (int in = 1; in < lanes; ++in)
        mesh.arc(corridor.back(), CB_NODE_DST, first_lane + in, CB_NODE_SRC, exit.jump);
    constexpr int protected_joint = 64, protected_local = secondary_local + 1;
    mesh.arc(sink, CB_NODE_DST, decoy, CB_NODE_JOINT, protected_first ? protected_joint : shared_joint);
    std::optional<Task> protected_owner;
    Route protected_route;
    if (protected_first)
    {
        constexpr Coord protected_driver{7, 4};
        auto &from = mesh.cell(protected_driver, "protected_driver", {{"O", true}});
        auto &to = mesh.cell(sink, "protected_sink", {{"I2", false}});
        auto &net = mesh.net(from, "O", to, "I2", "protected_grounding");
        net.route_protected = true;
        protected_owner = mesh.task(net, from, to, "I2");
        protected_route = {mesh.pin(protected_driver, output_local, true),
                           mesh.jump(protected_driver, sink, output_local, 76, 0, true)};
        mesh.ground(protected_route, sink, 76, protected_local, protected_joint);
        mesh.arc(sink, CB_NODE_JOINT, protected_joint, CB_NODE_LOCAL, input_local);
    }

    auto &owner_from = mesh.cell(owner_driver, "grounding_owner", {{"O", true}});
    auto &owner_to = mesh.cell(sink, "grounding_sink", {{"I1", false}});
    auto &incumbent = mesh.net(owner_from, "O", owner_to, "I1", "grounding_owner");
    const auto owner = mesh.task(incumbent, owner_from, owner_to, "I1");
    Route original{mesh.pin(owner_driver, output_local, true),
                   mesh.jump(owner_driver, sink, output_local, 71, 0, true)};
    mesh.ground(original, sink, 71, secondary_local, shared_joint);
    Route bypass{original.front(), mesh.jump(owner_driver, sink, output_local, 72, 1, true)};
    mesh.ground(bypass, sink, 72, secondary_local);
    mesh.finalize();
    mesh.store(owner, original);
    mesh.store(sibling_task, trunk);
    if (protected_owner)
        mesh.store(*protected_owner, protected_route);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const auto before = work(Engine::backward_join);
    const bool routed = active.finish(pnr::route_detail::traceMovingConnection(router, request));
    require(routed, "the disconnected occupied arrival hid the reachable later arrival");
    const auto expanded = work(Engine::backward_join) - before;
    require(expanded < (protected_first ? 100 : 800),
            "the first occupied arrival consumed " + std::to_string(expanded) + " reverse states");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(owner), bypass);
    expectPath(mesh.route(sibling_task), trunk);
    if (protected_owner)
        expectPath(mesh.route(*protected_owner), protected_route);
    mesh.audit();
}
// Reach the later occupied DST after an early disconnected or protected Grounding entry.
// Called by case741() with both owner policies.

} // namespace

void checkOccupiedTakeoffGroundingComponent(bool direct_grounding_required)
{
    using namespace fpga;
    using pnr::route_detail::MovingForwardProbe;
    Mesh mesh(10, 10);
    constexpr Coord driver{1, 4}, branch{2, 4}, sibling{2, 3}, approach{5, 4}, sink{8, 4};
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &load = mesh.cell(sibling, "retained_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", load, "I0", "request");
    const auto sibling_task = mesh.task(*request.net, *request.from, load);
    const auto trunk = mesh.line({driver, branch, sibling});
    Route expected{trunk[0], trunk[1], mesh.jump(branch, approach, landing_node)};
    const auto takeoff_owner = occupyJump(mesh, expected.back());
    if (direct_grounding_required)
    {
        const auto sink_owner = connection(mesh, {7, 1}, {9, 4});
        const auto occupied = mesh.line({{7, 1}, {8, 3}, sink, {9, 4}});
        mesh.store(sink_owner, occupied);
        mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_LOCAL, input_local);
    }
    else
    {
        expected.push_back(mesh.jump(approach, sink, landing_node));
        mesh.ground(expected, sink, landing_node);
    }
    mesh.finalize();
    mesh.store(sibling_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    const bool routed = active.finish(pnr::route_detail::traceMovingConnection(
        router, request, true, MovingForwardProbe::before_endpoint_relocation));
    const bool direct_scan = std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=occupied_takeoff reason=local_grounding_component");
    });
    require(routed != direct_grounding_required && direct_scan == direct_grounding_required,
            "Moving did not use the free Grounding component to choose the occupied Takeoff search");
    if (routed)
        expectPath(mesh.route(request), expected);
    expectPath(mesh.route(takeoff_owner.task), routed ? takeoff_owner.bypass : takeoff_owner.original);
    expectPath(mesh.route(sibling_task), trunk);
    mesh.audit();
}
// Limit occupied Takeoffs to the sink Crossbar when all its free Grounding stays local.
// Called by case741() with a blocked final DST and with a free JUMP from the occupied approach.

static void checkPackedGroundingComponent()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, branch{3, 4}, sibling{3, 2}, sink{8, 4}, other_source{8, 6};
    constexpr int shared_joint = 35, other_dst = 33;
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &target = mesh.cell(sink, "packed_sink", {{"I0", false}, {"I1", false}}, true);
    auto &other_driver = mesh.cell(other_source, "other_driver", {{"O", true}});
    auto &other_sink = mesh.cell(sibling, "sibling", {{"I0", false}});
    auto &net = mesh.net(driver, "O", target, "I0", "request");
    mesh.net(driver, "O", other_sink, "I0", "request");
    mesh.net(other_driver, "O", target, "I1", "other_input");
    auto request = mesh.task(net, driver, target);
    request.fanout = true;
    target.outline.fixed = driver.outline.fixed = true;
    const auto retained = mesh.task(net, driver, other_sink);
    const auto trunk = mesh.line({source, branch, sibling});
    mesh.jump(branch, sink, landing_node);
    mesh.jump(other_source, sink, output_local, other_dst, 1, true);
    mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_JOINT, shared_joint);
    mesh.arc(sink, CB_NODE_DST, other_dst, CB_NODE_JOINT, shared_joint);
    mesh.arc(sink, CB_NODE_JOINT, shared_joint, CB_NODE_LOCAL, input_local);
    mesh.arc(sink, CB_NODE_JOINT, shared_joint, CB_NODE_LOCAL, secondary_local);
    mesh.finalize();
    mesh.store(retained, trunk);
    require(packedInputJointReservations(mesh.tile(sink), &target, "I0").testBit(shared_joint),
            "the other packed input must reserve the only Grounding JOINT");

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    require(!active.finish(pnr::route_detail::traceMovingConnection(router, request)),
            "the Fanout used a JOINT reserved by the other input");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_SKIP phase=retained_tree reason=disconnected_grounding");
    }), "the free component scan passed through the reserved Grounding JOINT");
    expectPath(mesh.route(retained), trunk);
    mesh.audit();
}
// Reject a Fanout component whose only connection shares a reserved packed-input JOINT.
// Called by case741() for the placed Moving Grounding check.

void case741()
{
    checkRetainedGrounding(false);
    checkRetainedGrounding(false, true);
    checkRetainedGrounding(false, true, RemoteApproach::jump);
    checkRetainedGrounding(false, false, RemoteApproach::local);
    checkRetainedGrounding(false, false, RemoteApproach::local_with_jump);
    checkRetainedGrounding(true);
    checkPackedGroundingReservation(true);
    checkPackedGroundingReservation(false);
    checkSeparateDriverGrounding();
    checkSeparateDriverGrounding(true);
    checkSeparateDriverWiderGrounding();
    checkRetainedGroundingJumpBounds(9, false);
    checkRetainedGroundingJumpBounds(6, true);
    checkWiderOccupiedGrounding(false);
    checkWiderOccupiedGrounding(true);
    checkLaterOccupiedGrounding(false);
    checkLaterOccupiedGrounding(true);
    checkOccupiedTakeoffGroundingComponent(true);
    checkOccupiedTakeoffGroundingComponent(false);
    checkPackedGroundingComponent();
}
// Verify that the Moving Fanout skips disconnected branches and preserves reachable cuts.
// Called by runRoutingEngineRegression() for 7.41_moving_skips_disconnected_retained_grounding.

} // namespace routing_engines
