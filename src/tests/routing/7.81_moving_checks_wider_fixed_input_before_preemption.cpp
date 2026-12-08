#include "Mesh.h"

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

} // namespace

void case781()
{
    checkWiderFixedInput(true);
    checkWiderFixedInput(false);
}
// Exercise both outcomes for a nested fixed input before preemption.
// Called by runRoutingEngineRegression() for 7.81_moving_checks_wider_fixed_input_before_preemption.

} // namespace routing_engines
