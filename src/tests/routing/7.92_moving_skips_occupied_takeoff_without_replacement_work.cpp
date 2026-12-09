#include "Mesh.h"
#include "RouteReplacementBudget.h"

namespace routing_engines
{
namespace
{

void checkOccupiedTakeoffAfterGrounding(bool replacement_spent, bool nested_trunk_move = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord driver{1, 4}, relay{4, 5}, sink{8, 4}, sibling_at{1, 3};
    constexpr Coord incumbent_driver{0, 3}, incumbent_sink{5, 7}, new_sink{3, 2};
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    request.from->outline.fixed = true;
    auto &sibling = mesh.cell(sibling_at, "sibling", {{"I0", false}});
    mesh.net(*request.from, "O", sibling, "I0", "request");
    const auto retained = mesh.task(*request.net, *request.from, sibling);
    const auto trunk = mesh.line({driver, sibling_at});

    const auto incumbent = connection(mesh, incumbent_driver, incumbent_sink);
    const auto takeoff = mesh.jump(driver, relay, output_local, 94, 0, true);
    Route occupied{mesh.pin(incumbent_driver, output_local, true),
                   mesh.jump(incumbent_driver, driver, output_local, 70, 7, true),
                   mesh.jump(driver, relay, 70, takeoff.dst),
                   mesh.jump(relay, incumbent_sink, takeoff.dst, 93, 7)};
    mesh.ground(occupied, incumbent_sink, 93);
    Route replacement{occupied[0], occupied[1], mesh.jump(driver, incumbent_sink, 70, 93, 8)};
    mesh.ground(replacement, incumbent_sink, 93);
    Route placed{mesh.pin(driver, output_local, true), takeoff, mesh.jump(relay, sink, takeoff.dst, 95)};
    mesh.ground(placed, sink, 95);
    mesh.packable(new_sink);
    const auto moved = mesh.line({driver, new_sink});
    mesh.finalize();
    mesh.store(retained, trunk);
    mesh.store(incumbent, occupied);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = router.fanout_preemption_enabled = true;
    router.moving_trunks_stage = nested_trunk_move;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(request.from);
    const RouteReplacementBudget replacement_budget(2 * full_search_states_per_hop);
    if (replacement_spent)
    {
        size_t unscoped_work = 0;
        RouteReplacementBudget::workLeft(unscoped_work) = 0;
    }
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    const auto before = work(Engine::moving_destination);
    const bool connected = traceMovingConnection(router, request, true, MovingForwardProbe::before_endpoint_relocation);
    require(connected == !replacement_spent, "the placed probe made the wrong decision for the occupied Takeoff");
    if (replacement_spent)
    {
        const auto expanded = work(Engine::moving_destination) - before;
        require(expanded <= 3,
                "the occupied Takeoff expanded beyond the free starts: " + std::to_string(expanded));
        std::string reason;
        require(active.finish(router.routeWithSinkMoving(request, nullptr, &reason, false)), reason);
    }
    else
        require(active.finish(connected), "the occupied Takeoff did not finish with its owner replacement");
    expectPath(mesh.route(request), replacement_spent ? moved : placed);
    expectPath(mesh.route(retained), trunk);
    expectPath(mesh.route(incumbent), replacement_spent ? occupied : replacement);
    mesh.audit();
}
// Exercise the same occupied Takeoff with a spent and an available transit replacement allowance.
// Called by case792() to check moved and placed completion and the nested trunk probe.

} // namespace

void case792()
{
    checkOccupiedTakeoffAfterGrounding(true);
    checkOccupiedTakeoffAfterGrounding(true, true);
    checkOccupiedTakeoffAfterGrounding(false);
}
// Check that a spent transit allowance leaves enough work for free destination placement.
// Called by runRoutingEngineRegression() for 7.92_moving_skips_occupied_takeoff_without_replacement_work.

} // namespace routing_engines
