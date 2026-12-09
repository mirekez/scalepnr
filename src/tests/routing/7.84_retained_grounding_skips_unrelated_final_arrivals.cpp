#include "Mesh.h"
#include "TraceRouteBackward.h"

namespace routing_engines
{
void case784()
{
    using namespace fpga;
    Mesh mesh(12, 8);
    constexpr Coord driver{1, 4}, retained{2, 4}, sibling{2, 5};
    constexpr Coord relay{5, 4}, sink{7, 4};
    auto trunk = connection(mesh, driver, sibling);
    const auto trunk_path = mesh.line({driver, retained, sibling});
    Route expected{mesh.jump(retained, relay, landing_node),
                   mesh.jump(relay, sink, landing_node)};
    mesh.ground(expected, sink, landing_node);
    mesh.finalize();
    mesh.store(trunk, trunk_path);

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 12);
    auto &sink_tile = mesh.tile(sink);
    const auto ingress = pnr::RouteEndpoints::compactIngress(sink_tile, input_local, {landing_node, -1, -1});
    const pnr::RouteLandingOffsets anchors{{{&mesh.tile(retained), landing_node}, 0}};
    const pnr::RouteEndpoints endpoints;
    pnr::TraceRouteBackward trace;
    trace.docking = &endpoints;
    trace.retained_anchors = &anchors;
    trace.engine = Engine::backward_join;
    const auto single_jump = trace.run(sink_tile, {}, retained, index, nullptr, &ingress, {}, nullptr, 1);
    require(!single_jump.success && single_jump.fragments.empty(),
            "a single JUMP cannot reach the retained arrival through the relay");
    require(single_jump.expanded == 1,
            "the final reverse JUMP opened " + std::to_string(single_jump.expanded) + " states");

    const auto two_jumps = trace.run(sink_tile, {}, retained, index, nullptr, &ingress, {}, nullptr, 2);
    require(two_jumps.success && two_jumps.completed_from_anchor && two_jumps.anchor_id == 0,
            "the relay must remain eligible for a deeper Grounding proof");
    expectPath(two_jumps.fragments, expected);
    expectPath(mesh.route(trunk), trunk_path);
    mesh.audit();
}
// Reject unrelated final reverse arrivals and keep the same route eligible at a larger hop limit.
// Called by runRoutingEngineRegression() for 7.84_retained_grounding_skips_unrelated_final_arrivals.
}
