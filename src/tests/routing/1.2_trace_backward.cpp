#include "Mesh.h"

namespace routing_engines
{

// Verify reverse transit through one JOINT, one LOCAL, and a direct arc.
// Used by 1.2_trace_backward.
void case12()
{
    using namespace fpga;
    Mesh m;
    const Coord source{0, 3}, sink{9, 3};
    Route proposed{m.pin(source, output_local, true),
                   m.jump(source, {2, 3}, output_local, landing_node, 0, true),
                   m.jump({2, 3}, {4, 3}, landing_node, landing_node, 0, false, 305),
                   m.jump({4, 3}, {6, 3}, landing_node),
                   m.jump({6, 3}, sink, landing_node)};
    auto &relay = m.tile({4, 3});
    relay.cb_type->dst_src[landing_node].jump.clearBit(proposed[3].jump);
    m.arc({4, 3}, CB_NODE_DST, landing_node, CB_NODE_LOCAL, 306);
    m.arc({4, 3}, CB_NODE_LOCAL, 306, CB_NODE_SRC, proposed[3].jump);
    m.ground(proposed, sink, landing_node);
    m.finalize();
    auto index = pnr::buildBackwardResolveIndex(m.device, sink, 10);
    const auto traced = pnr::traceBackwardToTakeoff(
        m.tile(sink), NodeMask{0, 1} << input_local, source, index,
        [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
        {
            choice.local = output_local;
            return tile.coord == source && src == proposed[1].jump;
        });
    require(traced.success && traced.expanded == 4, "expected one reverse call per landing Tile");
    expectPath(traced.fragments, proposed);
    require(std::ranges::any_of(traced.fragments, [](const Wire &wire)
    {
        return wire.type == Wire::WIRE_ROUTE_EDGE && wire.to_node_type == CB_NODE_LOCAL &&
               wire.to_node == 306;
    }), "backward trace lost the LOCAL relay");
    m.audit();
}

} // namespace routing_engines
