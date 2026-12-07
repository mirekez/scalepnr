#include "Mesh.h"

#include "RouteMoving.h"

namespace routing_engines
{

void case764()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(24, 12);
    constexpr Coord driver{7, 4}, farther{12, 4}, closer{14, 4};
    constexpr Coord sibling{13, 3}, sink{20, 4}, approach{16, 4};
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &sibling_cell = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*request.from, "O", sibling_cell, "I0", "request");
    const auto trunk_task = mesh.task(*request.net, *request.from, sibling_cell);
    const auto trunk = mesh.line({driver, farther, closer, sibling});
    const auto expected = mesh.line({driver, farther, {14, 7}, {17, 7}, sink});

    for (int lane = 0; lane < 6; ++lane)
    {
        mesh.jump(closer, approach, landing_node, 80 + lane, lane);
        mesh.jump(approach, {18, 4}, 80 + lane, 97);
    }
    constexpr int unrelated_entry = 90;
    mesh.jump({18, 2}, sink, 190, unrelated_entry, 6, true);
    mesh.arc(sink, CB_NODE_DST, unrelated_entry, CB_NODE_JOINT, 220);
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
    const auto before_forward = work(Engine::moving_destination);
    require(traceMovingConnection(router, request), "the closer branch consumed the farther branch's Grounding work");
    require(work(Engine::backward_join) - before <= 5 * full_search_states_per_hop,
            "the retained branches exceeded the shared Grounding allowance");
    require(work(Engine::moving_destination) - before_forward <= 16,
            "the closer branch continued forward after exhausting its Grounding share");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(trunk_task), trunk);
    mesh.audit();
}
// Give a farther retained branch a Grounding attempt after a close branch tries several unproductive approaches.
// Called by runRoutingEngineRegression() for 7.64_moving_shares_grounding_between_branches.
// Each lane and each JOINT contributes distinct arcs to the fixture's physical graph.

} // namespace routing_engines
