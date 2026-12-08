#include "Mesh.h"
#include "TraceRouteBackward.h"

namespace routing_engines
{
void case775()
{
    using namespace fpga;
    Mesh mesh(22, 12);
    constexpr Coord driver{2, 8}, retained{3, 8}, sibling{3, 9};
    constexpr Coord detour{10, 9}, junction{16, 8}, sink{19, 8};
    auto trunk = connection(mesh, driver, sibling);
    const auto trunk_path = mesh.line({driver, retained, sibling});
    const auto last = mesh.jump(junction, sink, landing_node);
    Route expected{mesh.jump(retained, detour, landing_node),
                   mesh.jump(detour, junction, landing_node), last};
    mesh.ground(expected, sink, landing_node);
    constexpr int corridor_arrival = 80, lanes = 8;
    mesh.jump({7, 8}, junction, corridor_arrival, corridor_arrival);
    mesh.arc(junction, CB_NODE_DST, corridor_arrival, CB_NODE_SRC, last.jump);
    for (int x = 8; x <= 13; ++x)
        mesh.jump({x, 8}, {x - 1, 8}, corridor_arrival, corridor_arrival);
    for (int y = 3; y < 8; ++y)
        for (int lane = 0; lane < lanes; ++lane)
        {
            const auto exit = mesh.jump({13, y}, {13, y + 1}, corridor_arrival, corridor_arrival + lane, lane);
            for (int arrival = 1; arrival < lanes; ++arrival)
                mesh.arc({13, y}, CB_NODE_DST, corridor_arrival + arrival, CB_NODE_SRC, exit.jump);
        }
    mesh.finalize();
    mesh.store(trunk, trunk_path);

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 22);
    auto &sink_tile = mesh.tile(sink);
    const auto ingress = pnr::RouteEndpoints::compactIngress(sink_tile, input_local, {landing_node, -1, -1});
    const pnr::RouteLandingOffsets anchors{{{&mesh.tile(retained), landing_node}, 0}};
    const pnr::RouteEndpoints endpoints;
    pnr::TraceRouteBackward trace;
    trace.docking = &endpoints;
    trace.retained_anchors = &anchors;
    trace.engine = Engine::backward_join;
    trace.max_expansions = 200;
    const auto route = trace.run(sink_tile, {}, retained, index, nullptr, &ingress, {}, nullptr);
    require(route.success && route.completed_from_anchor, "the deep corridor hid the shallow retained route");
    require(route.expansions_used < 20,
            "the long first corridor made the retained search spend " + std::to_string(route.expansions_used) + " states");
    expectPath(route.fragments, expected);
    mesh.audit();
}
// Reach the shallow retained branch before tracing the nearer-looking corridor to full depth.
// Called by runRoutingEngineRegression() for 7.75_retained_grounding_checks_shallow_path_first.
// Each iteration creates a distinct JUMP or connecting lane in the synthetic Crossbars.
}
