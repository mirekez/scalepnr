#include "Mesh.h"
#include "TraceRouteBackward.h"

namespace routing_engines
{
void case782()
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
    constexpr int wrong_entry = 80;
    mesh.jump({14, 8}, junction, wrong_entry, wrong_entry);
    mesh.arc(junction, CB_NODE_DST, wrong_entry, CB_NODE_SRC, last.jump);
    constexpr int lanes = 8;
    for (int x = 6; x < 14; ++x)
        for (int lane = 0; lane < lanes; ++lane)
        {
            const auto exit = mesh.jump({x, 8}, {x + 1, 8}, wrong_entry, wrong_entry + lane, lane);
            for (int arrival = 1; arrival < lanes; ++arrival)
                mesh.arc({x, 8}, CB_NODE_DST, wrong_entry + arrival, CB_NODE_SRC, exit.jump);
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
    constexpr size_t allowance = 200;
    size_t work_left = allowance;
    trace.max_expansions = allowance;
    trace.moving_work_left = &work_left;
    const auto route = trace.run(sink_tile, {}, retained, index, nullptr, &ingress, {}, nullptr, 8);
    require(route.success && route.completed_from_anchor && route.anchor_id == 0,
            "the first direct predecessor exhausted the retained Grounding search");
    require(route.expansions_used == allowance - work_left && work_left > 0,
            "the retained Grounding exhausted or miscounted its shared allowance");
    require(route.expansions_used < 20,
            "the shorter physical approach took " + std::to_string(route.expansions_used) + " states");
    expectPath(route.fragments, expected);
    expectPath(mesh.route(trunk), trunk_path);
    mesh.audit();
}
// Prove a remote retained suffix past an earlier predecessor's disconnected corridor.
// Called by runRoutingEngineRegression() for 7.82_retained_grounding_checks_later_predecessor.
// Each lane and Tile adds an independent connection to the branching corridor.
}
