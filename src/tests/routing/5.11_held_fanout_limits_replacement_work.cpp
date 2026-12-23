#include "ReplacementWork.h"

namespace routing_engines
{
namespace
{
void checkRetainedFanoutReplacementLimit(bool recovery)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(16, 10);
    constexpr Coord driver{12, 2}, sink{12, 4}, sibling_sink{12, 5};
    constexpr Coord incumbent_driver{3, 3}, retained{7, 3}, contested_arrival{13, 4};
    constexpr Coord incumbent_sink{12, 8};
    constexpr int requester_arrival = 41, retained_dst = 70, joint = 63;
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &sibling_cell = mesh.cell(sibling_sink, "sibling", {{"I0", false}});
    mesh.net(*request.from, "O", sibling_cell, "I0", "request");
    const auto sibling = mesh.task(*request.net, *request.from, sibling_cell);
    Route tree{mesh.pin(driver, output_local, true),
               mesh.jump(driver, sink, output_local, requester_arrival, 1, true),
               mesh.jump(sink, sibling_sink, requester_arrival)};
    mesh.ground(tree, sibling_sink, anchor_node);
    Route terminal;
    mesh.ground(terminal, sink, requester_arrival, input_local, joint);

    auto incumbent = connection(mesh, incumbent_driver, incumbent_sink);
    Route original{mesh.pin(incumbent_driver, output_local, true),
                   mesh.jump(incumbent_driver, retained, output_local, anchor_node, 0, true),
                   mesh.jump(retained, sink, anchor_node, retained_dst),
                   mesh.jump(sink, contested_arrival, retained_dst, anchor_node, 0, false, joint),
                   mesh.jump(contested_arrival, incumbent_sink, anchor_node)};
    mesh.ground(original, incumbent_sink, anchor_node);

    addReplacementWork(mesh, sink, retained_dst, incumbent_sink);
    mesh.finalize();
    mesh.store(sibling, tree);
    mesh.store(incumbent, original);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = router.fanout_preemption_enabled = true;
    router.moving_trunks_stage = recovery;
    router.route_progress_stage = recovery ? MOVING_TRUNKS_STAGE_INDEX : MOVING_DESTINATIONS_STAGE_INDEX;
    if (!recovery)
        router.moving_input_cells.insert(request.to);
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const auto before = work(Engine::preemption_replacement);
    const bool connected = recovery
        ? router.reconnectPlacedConnection(request, MovingForwardProbe::normal)
        : traceMovingConnection(router, request, true, MovingForwardProbe::before_endpoint_relocation);
    const auto expanded = work(Engine::preemption_replacement) - before;
    require(!connected, "the occupied Landing was accepted");
    const auto limit = recovery ? moving_trace_budget : 2 * full_search_states_per_hop;
    require(expanded == limit,
            "retained Fanout replacement expanded " + std::to_string(expanded) + " states");
    require(!active.finish(false), "the refused candidate finished the request");
    require(router.pending_route_todo.empty(), "the router deferred an occupied Landing");
    expectPath(mesh.route(sibling), tree);
    expectPath(mesh.route(incumbent), original);
    mesh.audit();
}
// Check held input and placed output replacement limits with a retained branch.
// Called by case511().

void checkSourceOnlyFanoutReplacementLimit()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(16, 10);
    constexpr Coord incumbent_driver{3, 3}, retained{7, 3}, original_driver{12, 4};
    constexpr Coord contested_arrival{13, 4}, sink{13, 6}, incumbent_sink{12, 8};
    constexpr int retained_dst = 70;
    auto requester = connection(mesh, original_driver, sink);
    requester.to->outline.fixed = true;
    requester.fanout = true;
    auto incumbent = connection(mesh, incumbent_driver, incumbent_sink);
    mesh.line({original_driver, contested_arrival, sink});
    Route original{mesh.pin(incumbent_driver, output_local, true),
                   mesh.jump(incumbent_driver, retained, output_local, anchor_node, 0, true),
                   mesh.jump(retained, original_driver, anchor_node, retained_dst),
                   mesh.jump(original_driver, contested_arrival, retained_dst),
                   mesh.jump(contested_arrival, incumbent_sink, anchor_node)};
    mesh.ground(original, incumbent_sink, anchor_node);

    addReplacementWork(mesh, original_driver, retained_dst, incumbent_sink);
    mesh.finalize();
    mesh.store(incumbent, original);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_preemption_enabled = router.fanout_preemption_enabled = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(requester.to);
    const auto before = work(Engine::preemption_replacement);
    const bool connected = router.routeFanoutTask(requester, 0, MovingForwardProbe::before_endpoint_relocation);
    const auto expanded = work(Engine::preemption_replacement) - before;
    require(!connected, "the occupied requester path was accepted");
    require(expanded == 2 * full_search_states_per_hop,
            "source-only replacement expanded " + std::to_string(expanded) + " states");
    require(router.pending_route_todo.empty(), "the router deferred the source-only request");
    expectPath(mesh.route(incumbent), original);
    mesh.audit();
}
// Check the replacement allowance when the Fanout starts from the driver.
// Called by case511().
}

void case511()
{
    checkRetainedFanoutReplacementLimit(false);
    checkRetainedFanoutReplacementLimit(true);
    checkSourceOnlyFanoutReplacementLimit();
}
// Exercise both starts for a held input and the normal placed output retry.
// Called by the routing engine harness in Run.cpp.
}
