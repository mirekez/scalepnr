#include "Mesh.h"

namespace routing_engines
{

void case8130()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{0, 4}, retained{1, 4}, sibling{1, 3};
    constexpr Coord turn{6, 5}, junction{6, 4}, inner{7, 4}, outer{8, 4}, sink{9, 4};
    const auto trunk = connection(mesh, driver, sibling);
    const auto trunk_path = mesh.line({driver, retained, sibling});
    Route expected{
        mesh.jump(retained, turn, landing_node),
        mesh.jump(turn, junction, landing_node),
        mesh.jump(junction, inner, landing_node),
        mesh.jump(inner, outer, landing_node),
        mesh.jump(outer, sink, landing_node),
    };
    mesh.ground(expected, sink, landing_node);

    constexpr int disconnected = 60;
    mesh.jump({8, 6}, outer, disconnected, disconnected);
    mesh.jump({7, 6}, inner, disconnected, disconnected);
    mesh.arc(outer, CB_NODE_DST, disconnected, CB_NODE_SRC, expected[4].jump);
    mesh.arc(inner, CB_NODE_DST, disconnected, CB_NODE_SRC, expected[3].jump);
    constexpr int lanes = 10;
    for (int x = 2; x < junction.x; ++x)
        for (int lane = 0; lane < lanes; ++lane)
        {
            const int dst = 70 + (x - 2) * lanes + lane;
            mesh.jump({x, 4}, junction, disconnected, dst, lane);
            mesh.arc(junction, CB_NODE_DST, dst, CB_NODE_SRC, expected[2].jump);
        }
    mesh.finalize();
    mesh.store(trunk, trunk_path);

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    auto &sink_tile = mesh.tile(sink);
    const auto ingress = pnr::RouteEndpoints::compactIngress(sink_tile, input_local, {landing_node, -1, -1});
    const pnr::RouteLandingOffsets anchors{{{&mesh.tile(retained), landing_node}, 0}};
    const pnr::RouteEndpoints endpoints;
    constexpr size_t allowance = 200;
    size_t work_left = allowance;
    pnr::TraceRouteBackward trace;
    trace.docking = &endpoints;
    trace.retained_anchors = &anchors;
    trace.engine = Engine::moving_trunk;
    trace.max_expansions = allowance;
    trace.moving_work_left = &work_left;
    const auto route = trace.run(sink_tile, {}, retained, index, nullptr, &ingress, {}, nullptr, 8);
    require(route.success && route.completed_from_anchor && route.anchor_id == 0,
            "nested direct predecessors exhausted their shares before finding the free turn");
    require(work_left > 0 && route.expansions_used == allowance - work_left,
            "the backward trace miscounted its retained work");
    expectPath(route.fragments, expected);
    expectPath(mesh.route(trunk), trunk_path);
    mesh.audit();
}
// Reach a free turn inside a remote Grounding branch with nested direct predecessors.
// Called by runRoutingEngineRegression() for 8.130_moving_keeps_nested_takeoff_work.
// Each lane contributes a different physical JUMP whose arrival has no onward route.

}
