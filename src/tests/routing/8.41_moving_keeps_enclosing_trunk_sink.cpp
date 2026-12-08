#include "Mesh.h"

namespace routing_engines
{

void case841()
{
    Mesh mesh;
    constexpr Coord parent_source{1, 5}, held_sink{1, 4};
    constexpr Coord alternate{7, 4}, child_sink{8, 4};
    auto &source = mesh.cell(parent_source, "parent_source", {{"O", true}});
    auto &shared = mesh.cell(held_sink, "parent_sink_and_child_driver",
                             {{"I0", false}, {"O", true}}, true);
    auto &sink = mesh.cell(child_sink, "child_sink", {{"I0", false}});
    source.outline.fixed = true;
    mesh.packable(alternate);

    auto &parent_net = mesh.net(source, "O", shared, "I0", "enclosing_trunk");
    auto &child_net = mesh.net(shared, "O", sink, "I0", "nested_trunk");
    const auto parent = mesh.task(parent_net, source, shared);
    auto child = mesh.task(child_net, shared, sink);

    const auto parent_route = mesh.line({parent_source, held_sink});
    const auto child_route = mesh.line({held_sink, {2, 4}, {4, 4}, {6, 4}, child_sink});
    mesh.line({alternate, child_sink}, output_local, input_local, 1);
    mesh.line({parent_source, {4, 5}, {7, 5}, alternate}, output_local, input_local, 1);
    mesh.finalize();
    mesh.store(parent, parent_route);

    auto &router = mesh.router;
    router.moving_stage = true;
    pnr::RouteDesign::ActiveRouteRequest enclosing_move(router, parent, true);
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    bool relocated = false;
    const bool complete = router.routeWithDriverMoving(
        child, nullptr, &reason, nullptr, &relocated, nullptr, &failure);
    require(complete && !router.route_stage_failed, reason);
    require(!relocated && shared.coord == held_sink,
            "nested Moving relocated the sink of a completed enclosing trunk");
    require(enclosing_move.finish(true) && router.routeTaskIsComplete(parent),
            "nested Moving left the enclosing trunk incomplete");
    expectPath(mesh.route(parent), parent_route);
    expectPath(mesh.route(child), child_route);
    mesh.audit();
}
// Keep a completed enclosing trunk's sink in place while tracing one of its outputs.
// Called by runRoutingEngineRegression() for 8.41_moving_keeps_enclosing_trunk_sink.

} // namespace routing_engines
