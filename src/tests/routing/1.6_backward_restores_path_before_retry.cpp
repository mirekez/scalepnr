#include "Mesh.h"
#include "TraceRouteBackward.h"

#include <algorithm>
#include <format>

namespace routing_engines
{

// Check that a full backward retry emits only its own contiguous retained route.
// Called by runRoutingEngineRegression() for 1.6_backward_restores_path_before_retry.
void case16()
{
    using namespace fpga;
    using namespace pnr;
    Mesh mesh(14, 8);
    constexpr Coord arrival{11, 4}, sink{2, 4};
    constexpr int lane_dst = 80, lanes = 8;

    for (int x = arrival.x; x > sink.x; --x)
    {
        const Coord from{x, sink.y}, to{x - 1, sink.y};
        for (int lane = 0; lane < lanes; ++lane)
        {
            const int dst = to == sink || lane == 0 ? anchor_node : lane_dst + lane;
            const auto edge = mesh.jump(from, to, anchor_node, dst, lane);
            for (int alternate = 1; alternate < lanes; ++alternate)
                mesh.arc(from, CB_NODE_DST, lane_dst + alternate, CB_NODE_SRC, edge.jump);
        }
    }
    mesh.arc(sink, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    auto index = buildBackwardResolveIndex(mesh.device, sink, 14);
    const RouteAnchorOffsets anchors{{{&mesh.tile(arrival), anchor_node}, 0}};
    const RouteEndpoints endpoints;
    TraceRouteBackward trace;
    trace.docking = &endpoints;
    trace.retained_anchors = &anchors;
    trace.max_expansions = 512;
    NodeMask pins;
    pins.setBit(input_local);
    const auto route = trace.visitBackward(mesh.tile(sink), pins, arrival, index,
                                 nullptr, nullptr, {}, nullptr, 12);

    require(route.success && route.completed_from_anchor && route.anchor_id == 0,
            "the retry did not reach the retained arrival");
    require(route.expansions_used > route_detail::fixed_trace_budget,
            "the fixture did not use more work than the short pass");
    const auto &path = route.fragments;
    require(!path.empty() && path.front().from == arrival && path.back().to == sink &&
                path.back().local == input_local,
            "the retry selected the wrong endpoint");
    const auto physical_jumps = std::ranges::count_if(path, [](const auto &wire) { return wire.from != wire.to; });
    require(physical_jumps == arrival.x - sink.x &&
                std::ranges::adjacent_find(path, [](const auto &left, const auto &right)
                { return left.to != right.from; }) == path.end(),
            std::format("the retry returned a disconnected path with {} JUMPs", physical_jumps));
    mesh.audit();
}

} // namespace routing_engines
