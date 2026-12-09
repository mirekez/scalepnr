#include "Mesh.h"

#include <algorithm>
#include <iterator>

namespace routing_engines
{

namespace
{

void checkWiderFixedInput(bool free_route)
{
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord driver_tile{7, 4}, sink_tile{8, 5}, outer_sink{9, 5};
    auto &driver = mesh.cell(driver_tile, "placed_driver", {{"O", true}});
    auto &sink = mesh.cell(sink_tile, "moved_sink", {{"I0", false}, {"O", true}});
    auto &consumer = mesh.cell(outer_sink, "consumer", {{"I0", false}});
    auto &net = mesh.net(driver, "O", sink, "I0", "held_fixed_input");
    auto &outgoing = mesh.net(sink, "O", consumer, "I0", "enclosing_output");
    const auto input = mesh.task(net, driver, sink);
    const auto enclosing = mesh.task(outgoing, sink, consumer);
    const auto trigger = mesh.line({sink_tile, outer_sink});
    Route occupied{mesh.pin(driver_tile, output_local, true),
        mesh.jump(driver_tile, sink_tile, output_local, 80, 3, true)};
    mesh.ground(occupied, sink_tile, 80);
    const auto victim = occupyJump(mesh, occupied[1]);
    const auto expected = free_route ? mesh.line({driver_tile, {1, 4}, sink_tile}) : occupied;
    mesh.finalize();
    mesh.store(enclosing, trigger);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(&sink);
    pnr::RouteDesign::ActiveRouteRequest move(router, enclosing, true);
    std::vector<Task> inputs{input};
    std::string reason;
    const bool finished = router.moveInputSources(inputs, &reason);
    require(finished, reason);
    require(router.route_stats.preempt_success == (free_route ? 0 : 1),
            "the fixed input did not prefer its free wider Takeoff before preemption");
    require(move.finish(true) && driver.coord == driver_tile && sink.coord == sink_tile,
            "the fixed input probe changed a placement");
    expectPath(mesh.route(input), expected);
    expectPath(mesh.route(enclosing), trigger);
    expectPath(mesh.route(victim.task), free_route ? victim.original : victim.bypass);
    mesh.audit();
}
// Check that a moved input prefers free wider routing and can still use a proved occupied Takeoff.
// Called by case781() with and without the free route.


void checkWiderFixedTrunkWithRetainedPrefix(bool exhaust_narrow)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord driver_tile{2, 9}, held_sink{2, 0}, prefix_tip{2, 2};
    auto task = connection(mesh, driver_tile, held_sink);
    const Route prefix{mesh.pin(driver_tile, output_local, true),
                       mesh.jump(driver_tile, {2, 3}, output_local, landing_node, 0, true),
                       mesh.jump({2, 3}, prefix_tip, landing_node)};
    const auto expected = mesh.line({driver_tile, {3, 8}, {9, 8}, {9, 2}, {3, 1}, held_sink});
    if (exhaust_narrow)
    {
        constexpr int unrelated_dst = 90, entry_joint = 220, relay_joint = 230;
        mesh.jump({1, 1}, held_sink, 190, unrelated_dst, 6, true);
        mesh.arc(held_sink, CB_NODE_DST, unrelated_dst, CB_NODE_JOINT, entry_joint);
        mesh.arc(held_sink, CB_NODE_JOINT, entry_joint, CB_NODE_JOINT, relay_joint);
        for (int joint = 240; joint < 2600; ++joint)
        {
            mesh.arc(held_sink, CB_NODE_JOINT, relay_joint, CB_NODE_JOINT, joint);
            mesh.arc(held_sink, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);
        }
    }

    mesh.finalize();
    mesh.store(task, prefix);
    mesh.tile(prefix_tip).cb.dst_busy.nodes.setBit(landing_node);
    mesh.audit();

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.fanout_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(task.to);
    require(!router.routeTaskIsComplete(task), "the fixture needs an unfinished retained input trunk");
    pnr::RouteDesign::ActiveRouteRequest request(router, task, true);
    const bool connected = traceMovingConnection(router, task, true,
                                                  MovingForwardProbe::before_endpoint_relocation);
    require(connected, "the held trunk skipped its free wider Takeoff at the current driver");
    const auto used_wider_takeoff = [&](const auto &event)
    {
        return event.contains("phase=source_backward") &&
               event.contains(exhaust_narrow ? "wide_takeoff=true" : "wider_retry=true") &&
               event.contains("success=true");
    };
    // Identify the placed Backward proof that widened after seeing a later JUMP.
    // Called by any_of() over the held connection's search decisions.
    require(std::ranges::any_of(router.failure_decisions, used_wider_takeoff),
            "the free path did not use the placed driver's seven-Tile retry");
    if (exhaust_narrow)
    {
        const auto left_wider_untried = [](const auto &event)
        {
            return event.contains("phase=source_backward") && event.contains("wider_untried=true");
        };
        // Find the narrow pass that spent its work after seeing an eligible wider JUMP.
        // Called by any_of() over the held connection's search decisions.
        require(std::ranges::any_of(router.failure_decisions, left_wider_untried),
                "the narrow proof did not spend its work before the wider attempt");
    }

    require(request.finish(connected) && router.route_stats.preempt_success == 0,
            "the free placed proof displaced another route");
    expectPath(mesh.route(task), expected);
    require(task.from->coord == driver_tile && task.to->coord == held_sink,
            "the placed check moved one of its endpoints");
    require(router.pending_route_todo.empty(), "the held input was deferred");
    mesh.audit();
}
// Reconnect an unfinished held input beyond the ordinary overshoot allowance.
// Called by case781() with enough narrow work to widen and with an exhausted narrow pass.

void checkWiderTakeoffBeforeDeepRetainedGrounding()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord driver{2, 9}, sink{2, 0}, prefix_tip{2, 1};
    auto task = connection(mesh, driver, sink);
    Route prefix{mesh.pin(driver, output_local, true),
                 mesh.jump(driver, {2, 5}, output_local, landing_node, 4, true)};
    for (int y = 5; y > 1; --y)
        prefix.push_back(mesh.jump({2, y}, {2, y - 1}, landing_node, landing_node, 4));
    const auto expected = mesh.line({driver, {3, 8}, {9, 8}, {9, 5}, {3, 5}, sink});

    constexpr int first_decoy = 80, first_lane = 100, lanes = 12;
    for (int y = 1; y <= 4; ++y)
    {
        auto entry = mesh.jump({3, y}, sink, first_lane, first_decoy + y, 12);
        mesh.arc(sink, CB_NODE_DST, first_decoy + y, CB_NODE_LOCAL, input_local);
        for (int lane = 1; lane < lanes; ++lane)
            mesh.arc({3, y}, CB_NODE_DST, first_lane + lane, CB_NODE_SRC, entry.jump);
        for (int x = 4; x <= 7; ++x)
            for (int lane = 0; lane < lanes; ++lane)
            {
                auto edge = mesh.jump({x, y}, {x - 1, y}, first_lane, first_lane + lane, lane);
                for (int from = 1; from < lanes; ++from)
                    mesh.arc({x, y}, CB_NODE_DST, first_lane + from, CB_NODE_SRC, edge.jump);
            }
    }

    mesh.arc(sink, CB_NODE_LOCAL, 59, CB_NODE_LOCAL, input_local);
    for (int joint = 240; joint < 2440; ++joint)
        mesh.arc(sink, CB_NODE_JOINT, joint, CB_NODE_LOCAL, 59);

    mesh.finalize();
    mesh.store(task, prefix);
    mesh.tile(prefix_tip).cb.dst_busy.nodes.setBit(landing_node);
    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(task.to);
    mesh.audit();
    pnr::RouteDesign::ActiveRouteRequest request(router, task, true);
    const bool connected = traceMovingConnection(router, task, true, MovingForwardProbe::before_endpoint_relocation);
    require(connected, "the held input missed the free wider Takeoff from its placed driver");
    const auto left_wider_untried = [](const auto &event)
    {
        return event.contains("phase=source_backward") && event.contains("wider_untried=true");
    };
    // Verify that the narrow placed proof observed a wider JUMP and could not try it.
    // Called by find_if() over the held connection's search decisions.
    const auto narrow = std::ranges::find_if(router.failure_decisions, left_wider_untried);
    require(narrow != router.failure_decisions.end(),
            "the narrow Takeoff did not leave an observed wider JUMP untried");
    const auto wider_takeoff = [](const auto &event)
    {
        return event.contains("phase=source_backward") && event.contains("wide_takeoff=true") &&
               event.contains("success=true");
    };
    // Identify a successful wider Takeoff from the mapped driver.
    // Called by find_if() over decisions after the narrow Takeoff.
    const auto wider = std::ranges::find_if(std::next(narrow), router.failure_decisions.end(), wider_takeoff);
    require(wider != router.failure_decisions.end(), "the mapped driver did not complete its wider Takeoff");
    require(std::none_of(std::next(narrow), wider, [](const auto &event)
    {
        return event.contains("CONNECTION_BEGIN phase=retained_tree ");
    }), "the deep retained trace ran before the already observed wider Takeoff");
    require(request.finish(connected), "the placed search left work unfinished");
    expectPath(mesh.route(task), expected);
    require(router.route_stats.preempt_success == 0 && task.from->coord == driver && task.to->coord == sink,
            "the free route needed a cut or a move");
    mesh.audit();
}
// Finish a held Trunk through the observed wider Takeoff before scanning deep retained branches.
// Called by case781() while both mapped endpoints remain available.

} // namespace

void case781()
{
    checkWiderFixedInput(true);
    checkWiderFixedInput(false);
    checkWiderFixedTrunkWithRetainedPrefix(false);
    checkWiderFixedTrunkWithRetainedPrefix(true);
    checkWiderTakeoffBeforeDeepRetainedGrounding();
}
// Exercise nearby Takeoff and retained or narrow Grounding exhaustion for a held trunk.
// Called by runRoutingEngineRegression() for 7.81_moving_checks_wider_fixed_input_before_preemption.

} // namespace routing_engines
