#include "Mesh.h"

#include <array>

namespace routing_engines
{

static void checkForwardWorkForLaterTakeoff(bool shared_takeoff)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(30, 12);
    constexpr Coord source{4, 3}, sibling{4, 1}, takeoff{4, 4}, sink{24, 9};
    constexpr int decoy_a = 90, decoy_b = 91, decoy_c = 92;
    auto task = connection(mesh, source, sink);
    task.fanout = true;
    task.from->outline.fixed = task.to->outline.fixed = true;
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*task.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*task.net, *task.from, other);
    const auto trunk = mesh.line({source, sibling});
    const auto expected = mesh.line({source, takeoff, {10, 5}, {16, 6}, {22, 7}, sink},
                                    output_local, input_local, shared_takeoff ? 1 : 0);

    std::array corridor{
        Coord{5, 3}, Coord{6, 3}, Coord{7, 3}, Coord{8, 3}, Coord{9, 3},
        Coord{10, 3}, Coord{11, 3}, Coord{12, 3}, Coord{13, 3}, Coord{14, 3},
        Coord{15, 3}, Coord{16, 3}, Coord{17, 3}, Coord{18, 3}, Coord{19, 3},
        Coord{20, 3}, Coord{21, 3}, Coord{22, 3}, Coord{23, 3}, Coord{24, 3},
    };
    if (shared_takeoff)
        for (auto &tile : corridor)
            tile = tile + Coord{5, 2};
    mesh.jump(shared_takeoff ? takeoff : source, corridor.front(),
              shared_takeoff ? landing_node : output_local, decoy_a, 0, !shared_takeoff);
    for (size_t i = 1; i < corridor.size(); ++i)
        for (int entry : {decoy_a, decoy_b, decoy_c})
        {
            mesh.jump(corridor[i - 1], corridor[i], entry, decoy_a);
            mesh.jump(corridor[i - 1], corridor[i], entry, decoy_b, 1);
            mesh.jump(corridor[i - 1], corridor[i], entry, decoy_c, 2);
        }
    mesh.arc(corridor.back(), CB_NODE_DST, decoy_a, CB_NODE_LOCAL, 181);
    mesh.arc(corridor.back(), CB_NODE_DST, decoy_b, CB_NODE_LOCAL, 182);
    mesh.arc(corridor.back(), CB_NODE_DST, decoy_c, CB_NODE_LOCAL, 183);
    mesh.finalize();
    mesh.store(trunk_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    const auto before = work(Engine::moving_destination);
    require(traceMovingConnection(router, task, true, MovingForwardProbe::protected_endpoint),
            "the first driver landing exhausted the placed search for a held Fanout sink");
    const auto expanded = work(Engine::moving_destination) - before;
    require(expanded <= fixed_trace_budget + 60,
            "the shallow driver route waited for a deep search of the dead first landing: " +
                std::to_string(expanded) + " states");
    require(task.from->coord == source && task.to->coord == sink,
            "the wire search changed a fixed placement");
    expectPath(mesh.route(trunk_task), trunk);
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Finish a shallow driver route before a deep search of the dead first landing.
// Called by case747() with competing routes that leave the driver or its first arrival.
// Different physical lanes create distinct paths at the same angle.

static void checkGroundingWorkForLaterTakeoff()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(22, 20);
    constexpr Coord driver{12, 6}, sink{11, 14}, sibling{12, 1};
    auto task = connection(mesh, driver, sink);
    task.fanout = true;
    task.from->outline.fixed = task.to->outline.fixed = true;
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*task.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*task.net, *task.from, other);
    const auto trunk = mesh.line({driver, sibling}, output_local, input_local, 8);
    const auto detour = mesh.line({driver, {6, 2}, {6, 8}, {6, 14}, sink});

    constexpr Coord false_landing{12, 11}, false_exit{12, 12}, unrelated{13, 13};
    constexpr int decoy_dst = 80, false_dst = 97, unrelated_dst = 190;
    for (int lane = 0; lane < 7; ++lane)
    {
        mesh.jump(driver, false_landing, output_local, decoy_dst + lane, lane, true);
        mesh.jump(false_landing, false_exit, decoy_dst + lane, false_dst);
    }
    mesh.arc(false_exit, CB_NODE_DST, false_dst, CB_NODE_LOCAL, 187);
    mesh.jump(unrelated, sink, output_local, unrelated_dst, 0, true);
    mesh.arc(sink, CB_NODE_DST, unrelated_dst, CB_NODE_JOINT, 220);
    mesh.arc(sink, CB_NODE_JOINT, 220, CB_NODE_JOINT, 230);
    for (int joint = 240; joint < 1000; ++joint)
    {
        mesh.arc(sink, CB_NODE_JOINT, 230, CB_NODE_JOINT, joint);
        mesh.arc(sink, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);
    }
    mesh.finalize();
    mesh.store(trunk_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    const auto before = work(Engine::backward_join);
    require(traceMovingConnection(router, task, true, MovingForwardProbe::protected_endpoint),
            "near driver landings spent all Grounding work before the free detour");
    require(work(Engine::backward_join) - before <= 5 * full_search_states_per_hop,
            "the later Takeoff exceeded the held Fanout's Grounding allowance");
    expectPath(mesh.route(trunk_task), trunk);
    expectPath(mesh.route(task), detour);
    require(task.from->coord == driver && task.to->coord == sink,
            "routing the held Fanout changed its placements");
    mesh.audit();
}
// Give a later first landing enough Grounding work to complete a held Fanout.
// Called by case747() with disconnected early landings and a free four-JUMP detour.
// Each decoy lane and JOINT contributes different arcs that the search must inspect.

static void checkShortRouteThroughSharedTakeoff()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(30, 12);
    constexpr Coord driver{4, 3}, first_landing{5, 3}, sink{24, 9}, sibling{4, 1};
    constexpr int east_lane = 90, alternate_lane = 91;
    auto task = connection(mesh, driver, sink);
    task.fanout = true;
    task.from->outline.fixed = task.to->outline.fixed = true;
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*task.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*task.net, *task.from, other);
    const auto trunk = mesh.line({driver, sibling});
    const auto expected = mesh.line({driver, first_landing, {5, 7}, {14, 9}, sink});
    mesh.jump(first_landing, {6, 3}, landing_node, east_lane);
    mesh.jump(first_landing, {6, 3}, landing_node, alternate_lane, 1);
    for (int x = 6; x < 17; ++x)
        for (int arrival : {east_lane, alternate_lane})
        {
            mesh.jump({x, 3}, {x + 1, 3}, arrival, east_lane);
            mesh.jump({x, 3}, {x + 1, 3}, arrival, alternate_lane, 1);
        }
    mesh.arc({17, 3}, CB_NODE_DST, east_lane, CB_NODE_LOCAL, 181);
    mesh.arc({17, 3}, CB_NODE_DST, alternate_lane, CB_NODE_LOCAL, 182);
    mesh.finalize();
    mesh.store(trunk_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    const auto before = work(Engine::moving_destination);
    require(traceMovingConnection(router, task, true, MovingForwardProbe::protected_endpoint),
            "the shared first landing exhausted its allowance before the four-JUMP route");
    const auto expanded = work(Engine::moving_destination) - before;
    require(expanded <= fixed_trace_budget,
            "the four-JUMP route waited for a deeper detour: " + std::to_string(expanded) + " states");
    expectPath(mesh.route(trunk_task), trunk);
    expectPath(mesh.route(task), expected);
    require(task.from->coord == driver && task.to->coord == sink,
            "the shared Takeoff changed an endpoint placement");
    mesh.audit();
}
// Check a short turn through the same first landing that leads to a deeper disconnected corridor.
// Called by case747() for a free four-JUMP route from a held endpoint.
// Each lane adds a different Crossbar path to the shared departure.

static void checkExhaustedTakeoffIsNotRepeated()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord driver{1, 4}, sink{8, 4}, sibling{1, 5}, revisited{5, 4};
    constexpr std::array turns{Coord{5, 3}, Coord{4, 4}, Coord{5, 5}};
    constexpr int first_arrival = 90, sink_arrival = 100;
    auto task = connection(mesh, driver, sink);
    task.fanout = true;
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*task.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*task.net, *task.from, other);
    const auto trunk = mesh.line({driver, sibling});
    mesh.jump(driver, revisited, output_local, first_arrival, 0, true);
    for (size_t visit = 0; visit < turns.size(); ++visit)
    {
        const int arrival = first_arrival + static_cast<int>(visit);
        mesh.jump(revisited, turns[visit], arrival, arrival);
        mesh.jump(turns[visit], revisited, arrival, arrival + 1);
    }
    mesh.jump(revisited, sink, first_arrival + static_cast<int>(turns.size()), sink_arrival);
    mesh.arc(sink, CB_NODE_DST, sink_arrival, CB_NODE_LOCAL, input_local);
    mesh.finalize();
    mesh.store(trunk_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(task.to);
    require(!traceMovingConnection(router, task, true, MovingForwardProbe::before_endpoint_relocation),
            "the only path required a fourth Tile visit");
    const auto attempted = std::ranges::count_if(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_END phase=source_backward");
    });
    require(attempted == 1, "the exhausted Takeoff ran " + std::to_string(attempted) + " times");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("reason=unchanged_takeoff_exhausted");
    }), "the later phase never requested the already exhausted Takeoff");
    expectPath(mesh.route(trunk_task), trunk);
    mesh.audit();
}
// Reject a fanout whose only path needs four visits to the same Tile and avoid a duplicate proof.
// Called by case747() for an exhausted fixed-driver Takeoff.
// The turns give each visit its own numeric DST and physical JUMP.

void case747()
{
    checkForwardWorkForLaterTakeoff(false);
    checkForwardWorkForLaterTakeoff(true);
    checkGroundingWorkForLaterTakeoff();
    checkShortRouteThroughSharedTakeoff();
    checkExhaustedTakeoffIsNotRepeated();
}
// Bound the Forward and Grounding work spent on early Takeoffs for a held Fanout.
// Called by runRoutingEngineRegression() for 7.47_moving_held_fanout_tries_later_driver_takeoff.

} // namespace routing_engines
