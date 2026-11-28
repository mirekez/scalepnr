#include "Mesh.h"

namespace routing_engines
{

// Use I/O Grounding at a distance unavailable to ordinary bounded Grounding.
// Used by 3.4_io_grounding.
void case34()
{
    Mesh m;
    const Coord anchor{1, 7}, sink{9, 7};
    auto task = connection(m, {0, 7}, sink);
    const auto proposed = m.line({{0, 7}, anchor, {3, 6}, {5, 6}, {7, 7}, sink});
    const Coord relay{3, 6};
    m.tile(relay).cb_type->dst_src[landing_node].jump.clearBit(proposed[3].jump);
    m.arc(relay, fpga::CB_NODE_DST, landing_node, fpga::CB_NODE_JOINT, 305);
    m.arc(relay, fpga::CB_NODE_JOINT, 305, fpga::CB_NODE_JOINT, 306);
    m.arc(relay, fpga::CB_NODE_JOINT, 306, fpga::CB_NODE_SRC, proposed[3].jump);
    m.finalize();
    const NodeMask pins = NodeMask{0, 1} << input_local;
    Route ordinary;
    require(!fixedTrace(m, task, anchor, landing_node, ordinary, true),
            "ordinary trace completed an outside-window two-JOINT bridge");
    const auto result = pnr::dockIOB(m.tile(anchor), landing_node, {}, m.tile(sink), pins);
    require(result.success, "I/O Grounding did not use its wider square");
    expectPath(result.fragments, Route(proposed.begin() + 2, proposed.end()));
    m.audit();
}

} // namespace routing_engines
