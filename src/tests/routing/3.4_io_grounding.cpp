#include "Mesh.h"

namespace routing_engines
{

void case34()
{
    Mesh m;
    const Coord anchor{1, 7}, sink{9, 7};
    auto task = connection(m, {0, 7}, sink);
    const auto proposed = m.line({{0, 7}, anchor, {3, 6}, {5, 6}, {7, 7}, sink});
    const Coord relay{3, 6};
    m.tile(relay).cb_type->dst_src[landing_node].nodes.clearBit(proposed[3].jump);
    m.arc(relay, fpga::CB_NODE_DST, landing_node, fpga::CB_NODE_JOINT, 305);
    m.arc(relay, fpga::CB_NODE_JOINT, 305, fpga::CB_NODE_JOINT, 306);
    m.arc(relay, fpga::CB_NODE_JOINT, 306, fpga::CB_NODE_SRC, proposed[3].jump);
    m.finalize();
    const NodeMask pins = NodeMask{0, 1} << input_local;
    Route ordinary;
    require(fixedTrace(m, task, anchor, landing_node, ordinary, true),
            "ordinary transit could not cross the outside-window two-JOINT bridge");
    expectPath(ordinary, Route(proposed.begin() + 2, proposed.end()));
    fpga::releaseRouteLeases(ordinary);
    const auto result = pnr::fastSearchToGroundingAnchor(m.tile(anchor), landing_node, {}, m.tile(sink), pins);
    require(result.success, "explicit I/O Grounding could not search eight Tiles from the sink");
    expectPath(result.fragments, Route(proposed.begin() + 2, proposed.end()));

    auto &output = m.cell(sink, "package_output", {{"I", false}}, false, "OBUF", 0);
    m.tile(sink).type = fpga::Tile::TILE_IO;
    m.tile(sink).tile_type->type = fpga::Tile::TILE_IO;
    m.tile(sink).tile_type->pin_map.nodes[{"OBUF", "I", 0}].setBit(input_local);
    m.net(*task.from, "O", output, "I", "request");
    const auto io_task = m.task(*task.net, *task.from, output, "I");
    Route placed_io;
    m.tile(relay).cb_type->joint_src[306].nodes.clearBit(proposed[3].jump);
    m.finalize();
    const auto before = m.tile(anchor).cb_type->backward_masks;
    require(!fixedTrace(m, io_task, anchor, landing_node, placed_io, true) && placed_io.empty(),
            "the disconnected fixed I/O trace tried Grounding before reaching five Tiles");
    require(before && m.tile(anchor).cb_type->backward_masks == before,
            "a trace outside the handoff range replaced the loaded reverse masks");
    m.arc(relay, fpga::CB_NODE_JOINT, 306, fpga::CB_NODE_SRC, proposed[3].jump);
    m.finalize();
    const auto after_rebuild = m.tile(anchor).cb_type->backward_masks;
    require(fixedTrace(m, io_task, anchor, landing_node, placed_io, true),
            "the placed I/O route could not trace to the five-Tile handoff");
    require(after_rebuild && m.tile(anchor).cb_type->backward_masks == after_rebuild,
            "placed I/O Grounding replaced the loaded reverse masks");
    expectPath(placed_io, Route(proposed.begin() + 2, proposed.end()));
    fpga::releaseRouteLeases(placed_io);
    m.audit();
}
// Verify the I/O search radius, the trace handoff and reuse of loaded reverse masks.
// Called by runRoutingEngineRegression() for 3.4_io_grounding.

} // namespace routing_engines
