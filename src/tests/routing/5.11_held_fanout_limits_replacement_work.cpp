#include "Mesh.h"

namespace routing_engines
{
namespace
{
void addReplacementDeadEnds(Mesh &mesh, fpga::Coord retained_origin,
                            int retained_dst, fpga::Coord incumbent_sink)
{
    using namespace fpga;
    constexpr Coord outside{4, 5}, return_tile{5, 6}, isolated_approach{9, 7};
    constexpr int lanes = 8, lane_dst = 80, bypass_dst = 75, isolated_arrival = 65;
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(retained_origin, {11, 5}, retained_dst, lane_dst + lane, lane);
        for (int x = 11; x > 6; --x)
            for (int previous = 0; previous < lanes; ++previous)
                mesh.jump({x, 5}, {x - 1, 5}, lane_dst + previous, lane_dst + lane, lane);
        mesh.jump({6, 5}, outside, lane_dst + lane);
    }
    mesh.jump(outside, return_tile, landing_node);
    mesh.jump(return_tile, incumbent_sink, landing_node, bypass_dst);
    mesh.arc(incumbent_sink, CB_NODE_DST, bypass_dst, CB_NODE_LOCAL, input_local);

    const auto isolated_jump = mesh.jump(isolated_approach, incumbent_sink, output_local,
                                         isolated_arrival, 0, true);
    mesh.arc(incumbent_sink, CB_NODE_DST, isolated_arrival, CB_NODE_LOCAL, input_local);
    for (int joint = 100; joint < 2500; ++joint)
        mesh.arc(isolated_approach, CB_NODE_JOINT, joint, CB_NODE_SRC, isolated_jump.jump);
}
// Add an out-of-bounds return and an isolated input approach to a replacement graph.
// Called by checkRetainedFanoutReplacementLimit() and checkSourceOnlyFanoutReplacementLimit().
// The loops insert individual typed arcs at distinct Tiles and JOINTs.

void checkRetainedFanoutReplacementLimit()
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
    mesh.ground(tree, sibling_sink, landing_node);
    Route terminal;
    mesh.ground(terminal, sink, requester_arrival, input_local, joint);

    auto incumbent = connection(mesh, incumbent_driver, incumbent_sink);
    Route original{mesh.pin(incumbent_driver, output_local, true),
                   mesh.jump(incumbent_driver, retained, output_local, landing_node, 0, true),
                   mesh.jump(retained, sink, landing_node, retained_dst),
                   mesh.jump(sink, contested_arrival, retained_dst, landing_node, 0, false, joint),
                   mesh.jump(contested_arrival, incumbent_sink, landing_node)};
    mesh.ground(original, incumbent_sink, landing_node);

    addReplacementDeadEnds(mesh, sink, retained_dst, incumbent_sink);
    mesh.finalize();
    mesh.store(sibling, tree);
    mesh.store(incumbent, original);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = router.fanout_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const auto before = work(Engine::preemption_replacement);
    const bool connected = traceMovingConnection(router, request, true,
                                                  MovingForwardProbe::before_endpoint_relocation);
    const auto expanded = work(Engine::preemption_replacement) - before;
    require(!connected, "the occupied Grounding was accepted");
    require(expanded == 2 * full_search_states_per_hop,
            "held Fanout replacement expanded " + std::to_string(expanded) + " states");
    require(!active.finish(false), "the refused candidate finished the request");
    require(router.pending_route_todo.empty(), "the router deferred an occupied Grounding");
    expectPath(mesh.route(sibling), tree);
    expectPath(mesh.route(incumbent), original);
    mesh.audit();
}
// Check the replacement allowance when another branch remains connected.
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
                   mesh.jump(incumbent_driver, retained, output_local, landing_node, 0, true),
                   mesh.jump(retained, original_driver, landing_node, retained_dst),
                   mesh.jump(original_driver, contested_arrival, retained_dst),
                   mesh.jump(contested_arrival, incumbent_sink, landing_node)};
    mesh.ground(original, incumbent_sink, landing_node);

    addReplacementDeadEnds(mesh, original_driver, retained_dst, incumbent_sink);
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
    checkRetainedFanoutReplacementLimit();
    checkSourceOnlyFanoutReplacementLimit();
}
// Exercise both placed search starts for a held Fanout input.
// Called by the routing engine harness in Run.cpp.
}
