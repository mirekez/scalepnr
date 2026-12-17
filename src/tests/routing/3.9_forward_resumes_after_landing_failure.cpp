#include "Mesh.h"

namespace routing_engines
{

void case39()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, rejected{4, 4}, relay{5, 4}, sink{9, 4};
    auto task = connection(mesh, source, sink);
    const auto first = mesh.jump(source, rejected, output_local, anchor_node, 0, true);
    mesh.arc(rejected, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, 201);
    auto expected = mesh.line({source, relay, sink}, output_local, input_local, 2);
    auto &crossbar = *mesh.tile(source).cb_type;
    const int relay_src = expected[1].jump;
    const auto relay_anchor = crossbar.dst_by_src.get(relay_src).front();
    crossbar.dst_by_src[first.jump].push_back(relay_anchor);
    crossbar.local_src[output_local].nodes.clearBit(relay_src);
    expected[1].jump = expected[1].route_jump = first.jump;
    mesh.finalize();
    const auto anchors = mesh.device.resolveJumpTargets(mesh.tile(source), first.jump);
    require(anchors.size() == 2 && anchors[0].tile->coord == rejected &&
                anchors[1].tile->coord == relay,
            "the fixture must offer the disconnected anchor before the later relay");

    const NodeMask pins = NodeMask{0, 1} << input_local;
    Route route;
    bool complete = false;
    const auto connect = [&](size_t *landing_budget)
    {
        return pnr::route_detail::traceFixedConnection(
            mesh.tile(source), mesh.tile(sink), output_local, *task.to, task.to_port,
            route, 80, false, {}, &complete, &mesh.router.route_stats, &mesh.router,
            task.net, false, task.from, task.from_port, task.net_name, pins,
            false, nullptr, false, false, nullptr, {}, landing_budget);
    };
    // Trace the same placed connection with the caller's Landing allowance.
    // Called by case39() with a spent allowance and with the default allowance.
    size_t remaining = 1;
    const auto before_exhaustion = work(Engine::trace_forward);
    require(!connect(&remaining) && !complete && remaining == 0,
            "the first approach must spend the available Landing state");
    require(work(Engine::trace_forward) - before_exhaustion == 2,
            "forward search tried another JUMP after Landing ran out of states");

    const auto before = work(Engine::trace_forward);
    const bool routed = connect(nullptr);
    require(routed && complete, "failed Landing discarded the parent's later departure");
    require(work(Engine::trace_forward) - before == 3,
            "the forward trace did not test both arrivals at the approach");
    fpga::releaseRouteLeases(route);
    route.insert(route.begin(), expected.front());
    expectPath(route, expected);
    mesh.audit();
}
// Backtrack from a disconnected Landing anchor and prove the next departure.
// Called by runRoutingEngineRegression() for 3.9_forward_resumes_after_landing_failure.

} // namespace routing_engines
