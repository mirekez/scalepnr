#include "Mesh.h"

#include <array>
#include <charconv>
#include <format>

namespace routing_engines
{
namespace
{

// Prove a two-JUMP retained approach and check a protected final SRC once across both approaches.
// Called by case743() with an eligible transit and with a protected owner.
void checkPairedLanding(bool protected_owner)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{0, 4}, branch_point{2, 4}, sibling_at{2, 2};
    constexpr Coord relay{7, 4}, target_at{9, 4};
    constexpr int relay_dst = 37, target_dst = 41, joint = 63;
    auto &driver = mesh.cell(source, "fanout_driver", {{"O", true}});
    auto &sibling = mesh.cell(sibling_at, "stable_sink", {{"I0", false}});
    auto &target = mesh.cell(target_at, "placed_sink", {{"I0", false}});
    driver.outline.fixed = target.outline.fixed = true;

    auto &net = mesh.net(driver, "O", sibling, "I0", "signal");
    mesh.net(driver, "O", target, "I0", "signal");
    const auto seed = mesh.task(net, driver, sibling);
    auto branch = mesh.task(net, driver, target);
    branch.fanout = true;
    const auto seed_route = mesh.line({source, branch_point, sibling_at});
    const auto first_jump = mesh.jump(branch_point, relay, anchor_node, relay_dst, 2);
    const auto final_jump = mesh.jump(relay, target_at, relay_dst, target_dst, 2);
    Route expected{seed_route[0], seed_route[1], first_jump, final_jump};
    mesh.ground(expected, target_at, target_dst, input_local, joint);
    const auto transit = occupyJump(mesh, final_jump);
    transit.task.net->route_protected = protected_owner;
    std::optional<Task> second_seed;
    Route second_seed_route;
    if (protected_owner)
    {
        constexpr Coord second_sink{7, 5};
        constexpr int other_relay_dst = 44;
        auto &other_sibling = mesh.cell(second_sink, "second_stable_sink", {{"I0", false}});
        mesh.net(driver, "O", other_sibling, "I0", "signal");
        second_seed = mesh.task(net, driver, other_sibling);
        second_seed_route = {mesh.pin(source, output_local, true),
            mesh.jump(source, relay, output_local, other_relay_dst, 3, true),
            mesh.jump(relay, second_sink, other_relay_dst)};
        mesh.ground(second_seed_route, second_sink, anchor_node);
        mesh.arc(relay, CB_NODE_DST, other_relay_dst, CB_NODE_SRC, final_jump.jump);
    }
    mesh.finalize();
    mesh.store(seed, seed_route);
    if (second_seed)
        mesh.store(*second_seed, second_seed_route);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.fanout_preemption_enabled = router.route_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest repair(router, branch, true);
    const auto before = work(Engine::backward_join);
    const bool completed = pnr::route_detail::traceMovingConnection(router, branch, true);
    require(work(Engine::backward_join) - before < 512, "the two-jump proof exhausted its allowance");
    require(completed == !protected_owner, "the paired Landing used the wrong owner policy");
    require(repair.finish(completed) == completed, "Repair could not finish the displaced transit");
    expectPath(mesh.route(seed), seed_route);
    if (protected_owner)
    {
        const auto incoming = std::format("incoming=({},{})/{} ", relay.x, relay.y, final_jump.jump);
        const auto refused = std::ranges::count_if(router.failure_decisions, [&](const auto &decision)
        {
            return decision.contains("RETAINED_LANDING_REJECT") && decision.contains(incoming);
        });
        require(refused == 1, "the protected incoming SRC was checked " + std::to_string(refused) + " times");
        expectPath(mesh.route(*second_seed), second_seed_route);
        const auto binding = net.findRouteBinding(
            branch.from, branch.to, branch.from_port, branch.to_port, branch.net_name);
        require(binding.index >= net.routes.size(), "the protected owner was displaced");
    }
    else
        expectPath(mesh.route(branch), expected);
    expectPath(mesh.route(transit.task), protected_owner ? transit.original : transit.bypass);
    require(router.route_stats.preempt_success == (protected_owner ? 0 : 1),
            "the paired Landing should cut only the eligible transit");
    mesh.audit();
}

// Verify a long approach to an occupied final JUMP for a held input and after failed sink relocation.
// Called by case743() during the Moving Destinations regression.
void checkPairedLandingBeyondShortApproaches(bool held_input)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord source{9, 0}, retained{8, 1}, sibling_at{8, 2};
    constexpr Coord west{2, 3}, turn{7, 6}, approach{2, 7}, sink{8, 7};
    constexpr int west_dst = 37, turn_dst = 38, approach_dst = 39, sink_dst = 41;
    auto branch = connection(mesh, source, sink);
    branch.fanout = true;
    auto &sibling = mesh.cell(sibling_at, "held_fanout_sibling", {{"I0", false}});
    mesh.net(*branch.from, "O", sibling, "I0", "held_fanout");
    const auto seed = mesh.task(*branch.net, *branch.from, sibling);
    const auto trunk = mesh.line({source, retained, sibling_at});
    const auto final_jump = mesh.jump(approach, sink, approach_dst, sink_dst);
    Route expected{trunk[0], trunk[1], mesh.jump(retained, west, anchor_node, west_dst),
        mesh.jump(west, turn, west_dst, turn_dst, 1),
        mesh.jump(turn, approach, turn_dst, approach_dst), final_jump};
    mesh.ground(expected, sink, sink_dst);
    constexpr Coord owner_source{2, 5}, bypass_tile{6, 8}, onward{9, 8}, owner_sink{9, 9};
    constexpr int owner_dst = 71, bypass_dst = 72, onward_dst = 73, owner_sink_dst = 74;
    const auto owner = connection(mesh, owner_source, owner_sink);
    Route occupied{mesh.pin(owner_source, output_local, true),
        mesh.jump(owner_source, approach, output_local, owner_dst, 1, true),
        mesh.jump(approach, sink, owner_dst, sink_dst),
        mesh.jump(sink, onward, sink_dst, onward_dst),
        mesh.jump(onward, owner_sink, onward_dst, owner_sink_dst)};
    mesh.ground(occupied, owner_sink, owner_sink_dst);
    Route bypass{occupied[0], occupied[1], mesh.jump(approach, bypass_tile, owner_dst, bypass_dst),
        mesh.jump(bypass_tile, onward, bypass_dst, onward_dst)};
    bypass.insert(bypass.end(), occupied.end() - 3, occupied.end());
    mesh.finalize();
    mesh.store(seed, trunk);
    mesh.store(owner, occupied);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.moving_trunks_stage = held_input;
    router.route_preemption_enabled = router.fanout_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    if (held_input)
        router.moving_input_cells.insert(branch.to);
    pnr::RouteDesign::ActiveRouteRequest request(router, branch, true);
    const bool completed = held_input
        ? traceMovingConnection(router, branch, true, MovingForwardProbe::before_endpoint_relocation)
        : traceMovingConnection(router, branch, true);
    require(completed, held_input ? "held input missed the paired Landing" :
                                    "fixed endpoints missed the paired Landing after sink relocation failed");
    require(request.finish(completed), "the fanout and transit owner must finish together");
    expectPath(mesh.route(branch), expected);
    expectPath(mesh.route(seed), trunk);
    expectPath(mesh.route(owner), bypass);
    require(router.route_stats.preempt_success == 1, "the fanout must replace only the transit owner");
    mesh.audit();
}

// Use the reserved occupied Landing work after the free approach exhausts its share.
// Called by case743() with a held sink and with an additional earlier occupied ingress.
// The disconnected corridor needs distinct physical lanes across several Tiles.
void checkReservedLandingAfterFreeTrace(bool crowded_terminal)
{
    using namespace fpga;
    Mesh mesh(10, 10);
    constexpr Coord source{0, 4}, far_branch{4, 1}, near_branch{9, 2}, sibling_at{9, 3};
    constexpr Coord sink{9, 4}, corridor_end{9, 5};
    constexpr int first_arrival = 100, lanes = 12, free_terminal = 70, occupied_terminal = 71;
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sibling = mesh.cell(sibling_at, "stable_sink", {{"I0", false}});
    auto &load = mesh.cell(sink, "held_sink", {{"I0", false}});
    auto &net = mesh.net(driver, "O", sibling, "I0", "signal");
    mesh.net(driver, "O", load, "I0", "signal");
    const auto seed = mesh.task(net, driver, sibling);
    auto branch = mesh.task(net, driver, load);
    branch.fanout = true;
    const auto trunk = mesh.line({source, far_branch, {5, 1}, {6, 1},
                                 {7, 1}, {8, 1}, {9, 1}, near_branch, sibling_at});

    const auto final_jump = mesh.jump(near_branch, sink, anchor_node, occupied_terminal, 2);
    Route expected(trunk.begin(), trunk.end() - 3);
    expected.push_back(final_jump);
    mesh.ground(expected, sink, occupied_terminal);
    const auto transit = occupyJump(mesh, final_jump);

    std::optional<Task> decoy;
    Route decoy_route;
    if (crowded_terminal)
    {
        constexpr Coord decoy_source{5, 0}, decoy_departure{8, 4}, decoy_sink{7, 8};
        constexpr int decoy_terminal = 69, decoy_arrival = 91;
        decoy = connection(mesh, decoy_source, decoy_sink);
        decoy->net->route_protected = true;
        decoy_route = {mesh.pin(decoy_source, output_local, true),
                       mesh.jump(decoy_source, decoy_departure, output_local, decoy_arrival, 4, true),
                       mesh.jump(decoy_departure, sink, decoy_arrival, decoy_terminal, 4),
                       mesh.jump(sink, decoy_sink, decoy_terminal, anchor_node, 4)};
        mesh.ground(decoy_route, decoy_sink, anchor_node);
        mesh.arc(sink, CB_NODE_DST, decoy_terminal, CB_NODE_LOCAL, input_local);
        for (int dst = 200; dst < 720; ++dst)
            mesh.arc(decoy_departure, CB_NODE_DST, dst, CB_NODE_SRC, decoy_route[2].jump);
    }
    mesh.jump(corridor_end, sink, first_arrival, free_terminal, 3);
    mesh.arc(sink, CB_NODE_DST, free_terminal, CB_NODE_LOCAL, input_local);
    for (int joint = 1200; joint < 3600; ++joint)
    {
        mesh.arc(sink, CB_NODE_DST, free_terminal, CB_NODE_JOINT, joint);
        mesh.arc(sink, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);
    }
    for (int x = 3; x < corridor_end.x; ++x)
        for (int lane = 0; lane < lanes; ++lane)
        {
            const auto edge = mesh.jump({x, 5}, {x + 1, 5},
                                        first_arrival + lane, first_arrival + lane, lane);
            for (int entry = 0; entry < lanes; ++entry)
                mesh.arc({x, 5}, CB_NODE_DST, first_arrival + entry, CB_NODE_SRC, edge.jump);
        }
    mesh.finalize();
    mesh.store(seed, trunk);
    if (decoy)
        mesh.store(*decoy, decoy_route);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_preemption_enabled = router.fanout_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest request(router, branch, true);
    const auto before = work(Engine::backward_join);
    const bool completed = pnr::route_detail::traceMovingConnection(router, branch, true,
        pnr::route_detail::MovingForwardProbe::protected_endpoint);
    const auto expanded = work(Engine::backward_join) - before;
    require(completed, "the free trace hid the reserved Landing proof after " +
                       std::to_string(expanded) + " backward states");
    const auto &decisions = router.failure_decisions;
    require(std::ranges::any_of(decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_END phase=retained_tree") &&
               event.contains("docking_left=0 ") && event.contains("success=false ");
    }), "the free retained Landing should exhaust its allowance");
    require(std::ranges::any_of(decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_END phase=source_backward") &&
               event.contains("states_used=2000 ");
    }), "the independent placed-driver probe should exercise its own allowance");
    constexpr std::string_view reserve = " allowance=500 states_used=";
    const auto occupied = std::ranges::find_if(decisions, [&](const auto &event)
    {
        return event.contains("RETAINED_LANDING_JOIN") && event.contains(reserve);
    });
    require(occupied != decisions.end(), "the occupied Landing should receive the reserved 500 states");
    size_t occupied_states = 0;
    const auto parsed = std::from_chars(occupied->data() + occupied->find(reserve) + reserve.size(),
                                        occupied->data() + occupied->size(), occupied_states);
    require(parsed.ec == std::errc{} && occupied_states > 0 && occupied_states <= 500,
            "the occupied proof should use part of its reserved 500 states");
    require(request.finish(completed), "the occupied last JUMP did not keep its owner connected");
    expectPath(mesh.route(branch), expected);
    expectPath(mesh.route(seed), trunk);
    expectPath(mesh.route(transit.task), transit.bypass);
    if (decoy)
        expectPath(mesh.route(*decoy), decoy_route);
    mesh.audit();
}

// Connect a retained branch through available typed arcs and an occupied Landing JOINT.
// Called by case743() with a free terminal DST, with and without an overshooting approach.
// Each lane in the disconnected corridor must resolve to a distinct JUMP at every Tile.
void checkRetainedLandingWithOccupiedJoint(bool overshooting_corridor)
{
    using namespace fpga;
    Mesh mesh(10, 10);
    constexpr Coord source{1, 1}, branch_point{3, 1}, sibling_at{3, 0};
    constexpr Coord first_relay{4, 2}, last_relay{6, 2}, sink{8, 1};
    constexpr Coord victim_source{7, 3}, victim_sink{9, 2};
    constexpr int first_local = 80, relay_local = 81, terminal = 41, occupied_joint = 63;
    constexpr int victim_arrival = 92, victim_terminal = 93;
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sibling = mesh.cell(sibling_at, "old_sink", {{"I0", false}});
    auto &load = mesh.cell(sink, "new_sink", {{"I0", false}});
    auto &net = mesh.net(driver, "O", sibling, "I0", "request");
    mesh.net(driver, "O", load, "I0", "request");
    const auto seed = mesh.task(net, driver, sibling);
    auto branch = mesh.task(net, driver, load);
    branch.fanout = true;
    const auto trunk = mesh.line({source, branch_point, sibling_at});

    // Give the background sinks exact pin mappings so the relay LOCALs remain transit nodes.
    mesh.tile(branch_point).tile_type->pin_map.nodes[{"LUT6", "I0", 7}].setBit(background_input);
    mesh.tile(last_relay).tile_type->pin_map.nodes[{"LUT6", "I0", 7}].setBit(background_input);
    mesh.arc(branch_point, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, first_local);
    mesh.arc(last_relay, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, relay_local);
    Route expected{trunk[0], trunk[1],
        mesh.jump(branch_point, first_relay, first_local, anchor_node, 0, true),
        mesh.jump(first_relay, last_relay, anchor_node),
        mesh.jump(last_relay, sink, relay_local, terminal, 0, true)};
    mesh.ground(expected, sink, terminal, input_local, occupied_joint);
    if (overshooting_corridor)
    {
        constexpr Coord decoy_entry{6, 1};
        constexpr std::array corridor{
            Coord{1, 9}, Coord{2, 9}, Coord{3, 9}, Coord{4, 9}, Coord{5, 9},
            Coord{6, 9}, Coord{7, 9}, Coord{8, 9}, Coord{8, 8}, Coord{7, 7}, Coord{6, 7},
        };
        constexpr int decoy_dst = 100, lanes = 4;
        for (int lane = 0; lane < lanes; ++lane)
        {
            mesh.jump(decoy_entry, sink, decoy_dst + lane, terminal);
            for (int dst = decoy_dst; dst < decoy_dst + lanes; ++dst)
            {
                mesh.jump(corridor.back(), decoy_entry, dst, decoy_dst + lane, lane);
                for (size_t hop = 1; hop < corridor.size(); ++hop)
                    mesh.jump(corridor[hop - 1], corridor[hop], dst, decoy_dst + lane, lane);
            }
        }
    }

    const auto victim = connection(mesh, victim_source, victim_sink);
    Route original{mesh.pin(victim_source, output_local, true),
        mesh.jump(victim_source, sink, output_local, victim_arrival, 1, true),
        mesh.jump(sink, victim_sink, victim_arrival, victim_terminal, 1, false, occupied_joint)};
    mesh.ground(original, victim_sink, victim_terminal);
    Route replacement{original[0], original[1], mesh.jump(sink, victim_sink, victim_arrival, victim_terminal, 2)};
    mesh.ground(replacement, victim_sink, victim_terminal);
    mesh.finalize();
    mesh.store(seed, trunk);
    mesh.store(victim, original);
    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_preemption_enabled = router.fanout_preemption_enabled = true;
    pnr::RouteDesign::ActiveRouteRequest request(router, branch, true);
    const auto before = work(Engine::backward_join);
    const bool completed = pnr::route_detail::traceMovingConnection(router, branch, true,
        pnr::route_detail::MovingForwardProbe::protected_endpoint);
    require(completed, "the retained route could not use the free arrival behind an occupied Landing JOINT");
    require(!overshooting_corridor || work(Engine::backward_join) - before < 6000,
            "the occupied Landing spent its reverse allowance in the overshooting corridor");
    require(request.finish(completed), "the owner must keep a complete replacement route");
    expectPath(mesh.route(branch), expected);
    expectPath(mesh.route(seed), trunk);
    expectPath(mesh.route(victim), replacement);
    mesh.audit();
}

// Choose the retained route that leaves the incumbent's only bypass available.
// Called by case743() to detect restarting reverse search after the first complete route is refused.
void checkRetainedLandingContinuesAfterRefusal()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, branch_point{2, 4}, sibling_at{2, 3}, sink{8, 4};
    constexpr Coord shared_with_victim{5, 4}, first_last_hop{7, 4};
    constexpr Coord other_relay{4, 2}, other_last_hop{6, 3};
    constexpr Coord victim_source{8, 1}, victim_sink{8, 6};
    constexpr int victim_entry = 90, victim_terminal = 92, terminal = 41, joint = 63;
    auto &driver = mesh.cell(source, "resume_driver", {{"O", true}});
    auto &sibling = mesh.cell(sibling_at, "resume_sibling", {{"I0", false}});
    auto &load = mesh.cell(sink, "resume_sink", {{"I0", false}});
    driver.outline.fixed = load.outline.fixed = true;
    auto &net = mesh.net(driver, "O", sibling, "I0", "resume");
    mesh.net(driver, "O", load, "I0", "resume");
    const auto seed = mesh.task(net, driver, sibling);
    auto branch = mesh.task(net, driver, load);
    branch.fanout = true;
    const auto seed_route = mesh.line({source, branch_point, sibling_at});
    mesh.jump(branch_point, shared_with_victim, anchor_node, 80);
    mesh.jump(shared_with_victim, first_last_hop, 80, 81);
    mesh.jump(first_last_hop, sink, 81, terminal);
    Route expected{seed_route[0], seed_route[1],
        mesh.jump(branch_point, other_relay, anchor_node, 83),
        mesh.jump(other_relay, other_last_hop, 83, 84),
        mesh.jump(other_last_hop, sink, 84, terminal)};
    mesh.ground(expected, sink, terminal, input_local, joint);

    const auto victim = connection(mesh, victim_source, victim_sink);
    Route original{mesh.pin(victim_source, output_local, true),
        mesh.jump(victim_source, sink, output_local, victim_entry, 0, true),
        mesh.jump(sink, victim_sink, victim_entry, victim_terminal, 0, false, joint)};
    mesh.ground(original, victim_sink, victim_terminal);
    Route bypass{original[0], original[1],
        mesh.jump(sink, shared_with_victim, victim_entry, 80, 1),
        mesh.jump(shared_with_victim, victim_sink, 80, victim_terminal, 1)};
    mesh.ground(bypass, victim_sink, victim_terminal);
    mesh.finalize();
    mesh.store(seed, seed_route);
    mesh.store(victim, original);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.fanout_preemption_enabled = router.route_preemption_enabled = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest request(router, branch, true);
    const auto before = work(Engine::backward_join);
    require(pnr::route_detail::traceMovingConnection(router, branch, true,
        pnr::route_detail::MovingForwardProbe::protected_endpoint), "neither retained route passed replacement proof");
    const auto expanded = work(Engine::backward_join) - before;
    require(request.finish(true), "the retained route and its replacement did not finish together");
    expectPath(mesh.route(branch), expected);
    expectPath(mesh.route(seed), seed_route);
    expectPath(mesh.route(victim), bypass);
    mesh.audit();
    require(expanded < 22, "retained candidate search expanded " + std::to_string(expanded) + " states");
}

} // namespace

// Check retained Landing proofs for held inputs, fixed endpoints and protected owners.
// Called by runRoutingEngineRegression() for 7.43_moving_joins_paired_landing_from_retained_relay.
void case743()
{
    checkPairedLanding(false);
    checkPairedLanding(true);
    checkPairedLandingBeyondShortApproaches(true);
    checkPairedLandingBeyondShortApproaches(false);
    checkReservedLandingAfterFreeTrace(false);
    checkReservedLandingAfterFreeTrace(true);
    checkRetainedLandingWithOccupiedJoint(false);
    checkRetainedLandingWithOccupiedJoint(true);
    checkRetainedLandingContinuesAfterRefusal();
}

} // namespace routing_engines
