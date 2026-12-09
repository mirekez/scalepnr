#include "Mesh.h"
#include "RouteReplacementBudget.h"

namespace routing_engines
{
namespace
{

void checkRetainedGroundingReplacementWork(bool exhaust)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord source{1, 4}, branch_at{2, 4}, sibling_at{2, 3}, sink{8, 4};
    constexpr Coord owner_detour{5, 4}, first_approach{7, 4};
    constexpr Coord spare_relay{4, 2}, spare_approach{6, 3};
    constexpr Coord owner_source{8, 1}, owner_sink{8, 6};
    constexpr int owner_entry = 90, owner_terminal = 92, arrival = 41, contested_joint = 63;
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sibling = mesh.cell(sibling_at, "sibling", {{"I0", false}});
    auto &input = mesh.cell(sink, "input", {{"I0", false}});
    driver.outline.fixed = input.outline.fixed = true;
    auto &signal = mesh.net(driver, "O", sibling, "I0", "request");
    mesh.net(driver, "O", input, "I0", "request");
    const auto seed = mesh.task(signal, driver, sibling);
    auto request = mesh.task(signal, driver, input);
    request.fanout = true;
    const auto trunk = mesh.line({source, branch_at, sibling_at});

    mesh.jump(branch_at, owner_detour, landing_node, 80);
    mesh.jump(owner_detour, first_approach, 80, 81);
    mesh.jump(first_approach, sink, 81, arrival);
    Route expected{trunk[0], trunk[1],
        mesh.jump(branch_at, spare_relay, landing_node, 83),
        mesh.jump(spare_relay, spare_approach, 83, 84),
        mesh.jump(spare_approach, sink, 84, arrival)};
    mesh.ground(expected, sink, arrival, input_local, contested_joint);

    const auto incumbent = connection(mesh, owner_source, owner_sink);
    Route original{mesh.pin(owner_source, output_local, true),
        mesh.jump(owner_source, sink, output_local, owner_entry, 0, true),
        mesh.jump(sink, owner_sink, owner_entry, owner_terminal, 0, false, contested_joint)};
    mesh.ground(original, owner_sink, owner_terminal);
    Route replacement{original[0], original[1],
        mesh.jump(sink, owner_detour, owner_entry, 80, 1),
        mesh.jump(owner_detour, owner_sink, 80, owner_terminal, 1)};
    mesh.ground(replacement, owner_sink, owner_terminal);
    mesh.finalize();
    mesh.store(seed, trunk);
    mesh.store(incumbent, original);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.fanout_preemption_enabled = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    const RouteReplacementBudget replacement_work(exhaust ? 1 : 4000);
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    const auto join_before = work(Engine::backward_join);
    const auto replacement_before = work(Engine::preemption_replacement);
    const bool connected = traceMovingConnection(router, request, true, MovingForwardProbe::protected_endpoint);
    const auto joins = work(Engine::backward_join) - join_before;
    require(connected == !exhaust, "Grounding made the wrong decision with the available replacement work");
    require(active.finish(connected) == connected, "the request and incumbent did not finish together");
    expectPath(mesh.route(seed), trunk);
    expectPath(mesh.route(incumbent), exhaust ? original : replacement);
    if (exhaust)
    {
        require(work(Engine::preemption_replacement) - replacement_before == 1,
                "the first Grounding proof did not spend its replacement state");
        require(joins <= 20, "the reverse trace continued after replacement work ran out: " + std::to_string(joins));
    }
    else
        expectPath(mesh.route(request), expected);
    mesh.audit();
}
// Exercise the same occupied Grounding with a spent or available transit replacement allowance.
// Called by case790() with a one-state allowance and with normal replacement work.

} // namespace

void case790()
{
    checkRetainedGroundingReplacementWork(true);
    checkRetainedGroundingReplacementWork(false);
}
// Verify that occupied Grounding spends only useful reverse work and retains the owner's route on failure.
// Called by runRoutingEngineRegression() for 7.90_retained_grounding_stops_without_replacement_work.

} // namespace routing_engines
