#include "Mesh.h"

namespace routing_engines
{

void case12BridgeDepth()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{4, 4}, relay{6, 4}, sink{8, 4};
    constexpr int layers = 6, lanes = 6, first_joint = 40;
    auto task = connection(mesh, source, sink);
    const Wire source_pin = mesh.pin(source, output_local, true);
    const Wire takeoff = mesh.jump(source, relay, output_local, landing_node, 0, true);
    const Wire onward = mesh.jump(relay, sink, landing_node, landing_node, 0, false, first_joint);
    auto &tile = mesh.tile(relay);
    tile.cb_type->joint_src[first_joint].nodes.clearBit(onward.jump);
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.arc(relay, CB_NODE_DST, landing_node, CB_NODE_JOINT, first_joint + lane);
        for (int layer = 1; layer < layers; ++layer)
            for (int previous = 0; previous < lanes; ++previous)
                mesh.arc(relay, CB_NODE_JOINT, first_joint + (layer - 1) * lanes + previous,
                         CB_NODE_JOINT, first_joint + layer * lanes + lane);
        mesh.arc(relay, CB_NODE_JOINT, first_joint + (layers - 1) * lanes + lane,
                 CB_NODE_SRC, onward.jump);
    }
    Route grounding;
    mesh.ground(grounding, sink, landing_node);
    mesh.finalize();
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    const auto trace = pnr::traceBackwardToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
        sink, index, [&](Tile &candidate, int src, pnr::BackwardTakeoffChoice &choice)
        {
            choice.local = output_local;
            return candidate.coord == source && src == takeoff.jump;
        }, {}, nullptr, nullptr, 32768, {}, Engine::moving_trunk);
    require(trace.success && trace.expanded < 12,
            "the short depth pass exhausted the trace by retrying the same DST");
    Route selected{source_pin};
    selected.insert(selected.end(), trace.fragments.begin(), trace.fragments.end());
    mesh.store(task, std::move(selected));
    const auto &routed = mesh.route(task);
    require(std::ranges::count_if(routed, [](const Wire &wire) { return wire.from != wire.to; }) == 2,
            "the reverse trace did not finish through the two physical JUMPs");
    mesh.audit();
}
// Deepen the backward trace after one bridge reaches its hop limit.
// Called by runRoutingEngineRegression() for 1.2_trace_backward_bridge_depth.
// Each directed JOINT hop contributes a distinct arc to the relay topology.

} // namespace routing_engines
