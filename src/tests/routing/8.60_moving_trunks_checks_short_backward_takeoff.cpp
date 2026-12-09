#include "Mesh.h"

#include <algorithm>
#include <array>
#include <optional>

namespace routing_engines
{
namespace
{

void checkShortBackwardTakeoff()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(28, 16);
    constexpr Coord driver{1, 9}, sink{22, 4};
    auto task = connection(mesh, driver, sink);
    const auto expected = mesh.line({driver, {6, 8}, {11, 7}, {16, 6}, sink});
    constexpr int decoy_arrival = 84;
    constexpr Coord first_decoy{20, 5}, second_decoy{19, 5}, last_decoy{18, 5};
    constexpr int lanes = 14;
    const auto decoy_grounding = mesh.jump(first_decoy, sink, decoy_arrival, 18);
    mesh.arc(sink, CB_NODE_DST, 18, CB_NODE_LOCAL, input_local);
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.arc(first_decoy, CB_NODE_DST, decoy_arrival + lane, CB_NODE_SRC, decoy_grounding.jump);
        const auto into_approach = mesh.jump(second_decoy, first_decoy, decoy_arrival,
                                            decoy_arrival + lane, lane);
        const auto into_relay = mesh.jump(last_decoy, second_decoy, decoy_arrival,
                                         decoy_arrival + lane, lane);
        for (int predecessor = 1; predecessor < lanes; ++predecessor)
        {
            mesh.arc(second_decoy, CB_NODE_DST, decoy_arrival + predecessor,
                     CB_NODE_SRC, into_approach.jump);
            mesh.arc(last_decoy, CB_NODE_DST, decoy_arrival + predecessor, CB_NODE_SRC, into_relay.jump);
        }
    }
    constexpr std::array decoy_corridor{
        Coord{5, 8}, Coord{7, 8}, Coord{9, 8}, Coord{11, 8}, Coord{13, 8},
        Coord{15, 8}, Coord{17, 8},
    };
    constexpr int dead_takeoff_arrival = 112;
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(driver, decoy_corridor.front(), output_local,
                  dead_takeoff_arrival + lane, lane, true);
        for (size_t tile = 1; tile < decoy_corridor.size(); ++tile)
        {
            const auto jump = mesh.jump(decoy_corridor[tile - 1], decoy_corridor[tile],
                                        dead_takeoff_arrival, dead_takeoff_arrival + lane, lane);
            for (int predecessor = 1; predecessor < lanes; ++predecessor)
                mesh.arc(decoy_corridor[tile - 1], CB_NODE_DST, dead_takeoff_arrival + predecessor,
                         CB_NODE_SRC, jump.jump);
        }
    }
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest active(router, task, false);
    const auto forward_work = work(Engine::moving_destination);
    const auto backward_work = work(Engine::backward_join);
    const bool connected = traceMovingConnection(router, task, false);
    require(connected, "the four-JUMP placed Trunk did not complete");
    require(work(Engine::moving_destination) - forward_work < fixed_trace_budget / 4,
            "the placed Trunk traced deeply forward before checking the short Takeoff");
    require(work(Engine::backward_join) - backward_work <= full_search_states_per_hop,
            "the short backward Takeoff exceeded its Grounding allowance");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_backward") && event.contains("success=true");
    }), "the placed Trunk missed the short backward Takeoff");
    require(active.finish(connected), "the placed request remained active after routing");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Route a distant four-JUMP Trunk before the Forward trace enters disconnected exits.
// Called by case860() with a route inside the ordinary corridor.

void checkWiderBackwardTakeoff(bool occupied_grounding_probe)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(30, 16);
    constexpr Coord driver{1, 9}, sink{22, 4};
    auto task = connection(mesh, driver, sink);
    const auto expected = occupied_grounding_probe
        ? mesh.line({driver, {6, 8}, {8, 8}, {10, 8}, {12, 7}, {14, 7}, {16, 7},
                     {18, 6}, {24, 5}, {28, 4}, sink})
        : mesh.line({driver, {6, 8}, {12, 7}, {18, 6}, {24, 5}, {28, 4}, sink});

    constexpr int decoy_landing_base = 70, lane_base = 100, lanes = 14;
    mesh.arc(sink, CB_NODE_JOINT, 61, CB_NODE_JOINT, 62);
    mesh.arc(sink, CB_NODE_JOINT, 62, CB_NODE_JOINT, 63);
    mesh.arc(sink, CB_NODE_JOINT, 63, CB_NODE_LOCAL, input_local);
    for (int row = 5; row <= 9; ++row)
    {
        const Coord approach{20, row};
        const int landing = decoy_landing_base + row;
        const auto exit = mesh.jump(approach, sink, lane_base, landing, 1);
        mesh.arc(sink, CB_NODE_DST, landing, CB_NODE_JOINT, 61);
        for (int lane = 0; lane < lanes; ++lane)
        {
            mesh.arc(approach, CB_NODE_DST, lane_base + lane, CB_NODE_SRC, exit.jump);
            for (int x = 16; x < approach.x; ++x)
            {
                const auto edge = mesh.jump({x, row}, {x + 1, row}, lane_base, lane_base + lane, lane);
                for (int arrival = 1; arrival < lanes; ++arrival)
                    mesh.arc({x, row}, CB_NODE_DST, lane_base + arrival, CB_NODE_SRC, edge.jump);
            }

        }

    }

    std::optional<Task> owner;
    Route incumbent;
    if (occupied_grounding_probe)
    {
        constexpr Coord owner_driver{20, 12}, owner_approach{20, 8}, after_cut{22, 2}, owner_sink{24, 1};
        constexpr int owner_arrival = 91, owner_departure = 92, occupied_joint = 65;
        constexpr int occupied_approach = 93;
        owner = connection(mesh, owner_driver, owner_sink);
        incumbent = {mesh.pin(owner_driver, output_local, true),
                     mesh.jump(owner_driver, owner_approach, output_local, landing_node, 0, true),
                     mesh.jump(owner_approach, sink, landing_node, owner_arrival),
                     mesh.jump(sink, after_cut, owner_arrival, owner_departure, 0, false, occupied_joint),
                     mesh.jump(after_cut, owner_sink, owner_departure)};
        mesh.ground(incumbent, owner_sink, landing_node);
        constexpr Coord decoy{20, 5};
        const auto exit = mesh.jump(decoy, sink, lane_base, occupied_approach, 2);
        for (int lane = 1; lane < lanes; ++lane)
            mesh.arc(decoy, CB_NODE_DST, lane_base + lane, CB_NODE_SRC, exit.jump);
        Route blocked{exit};
        mesh.ground(blocked, sink, occupied_approach, input_local, occupied_joint);
    }

    mesh.finalize();
    if (owner)
        mesh.store(*owner, incumbent);
    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest active(router, task, false);
    const auto backward_before = work(Engine::backward_join);
    const auto wider_before = work(Engine::moving_trunk);
    require(active.finish(traceMovingConnection(router, task, occupied_grounding_probe)),
            "the placed Trunk missed the wider Grounding identified by the short probe");
    if (owner)
    {
        require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
        {
            return event.contains("phase=source_backward") && event.contains("wider_untried=true");
        }), "the short placed proof did not report its remaining wider Grounding approach");
        const std::string spent = "states_used=" + std::to_string(full_search_states_per_hop / 4);
        require(std::ranges::any_of(router.failure_decisions, [&](const auto &event)
        {
            return event.contains("phase=source_occupied_grounding") && event.contains(spent) &&
                   event.contains("success=false");
        }), "the early occupied Grounding must spend its separate allowance");
        require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
        {
            return event.contains("phase=source_backward") && event.contains("wide_takeoff=true") &&
                   event.contains("success=true");
        }), "the full placed proof did not use the wider corridor");
        expectPath(mesh.route(*owner), incumbent);
    }
    else
    {
        require(work(Engine::backward_join) - backward_before <= full_search_states_per_hop &&
                work(Engine::moving_trunk) - wider_before <= full_search_states_per_hop / 2,
                "the bounded wider retry exceeded its Grounding allowance");
        require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
        {
            return event.contains("phase=source_wider_arrivals") && event.contains("success=true");
        }), "the short placed proof skipped the wider first-arrival search");
    }

    require(router.route_stats.preempt_success == 0, "the free placed path preempted a route");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Route a distant placed Trunk whose Grounding arrives from beyond the ordinary corridor.
// Called by case860() with and without an occupied Grounding probe before the wider proof.

} // namespace

void case860()
{
    checkShortBackwardTakeoff();
    checkWiderBackwardTakeoff(false);
    checkWiderBackwardTakeoff(true);
}
// Check the short placed Backward probe and the wider route it can reveal.
// Called by runRoutingEngineRegression() for 8.60_moving_trunks_checks_short_backward_takeoff.

} // namespace routing_engines
