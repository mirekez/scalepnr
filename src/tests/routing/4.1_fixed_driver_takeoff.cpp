#include "Mesh.h"

namespace routing_engines
{

// Dock forward from the fixed driver to the exact reverse-trace anchor.
// Used by 4.1_fixed_driver_takeoff.
void case41()
{
    using namespace fpga;
    Mesh m;
    const Coord source{0, 4}, relay{2, 4}, anchor{5, 4}, sink{9, 4};
    const auto proposed = m.line({source, relay, anchor, sink});
    m.tile(relay).cb_type->dst_src[landing_node].jump.clearBit(proposed[2].jump);
    m.arc(relay, CB_NODE_DST, landing_node, CB_NODE_LOCAL, 306);
    m.arc(relay, CB_NODE_LOCAL, 306, CB_NODE_LOCAL, 307);
    m.arc(relay, CB_NODE_LOCAL, 307, CB_NODE_SRC, proposed[2].jump);
    m.finalize();
    auto index = pnr::buildBackwardResolveIndex(m.device, sink, 10);
    const NodeMask pins = NodeMask{0, 1} << input_local;
    const auto free_probe = [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
    {
        choice.local = output_local;
        return tile.coord == source && src == proposed[1].jump;
    };
    require(!pnr::traceBackwardToTakeoff(m.tile(sink), pins, source, index, free_probe).success,
            "fast trace crossed a two-LOCAL relay without Docking");
    const pnr::FixedDriverTakeoff fixed{&m.tile(source), NodeMask{0, 1} << output_local};
    const auto before = work(Engine::docking_forward);
    const auto result = pnr::traceBackwardToTakeoff(
        m.tile(sink), pins, source, index, {}, {}, nullptr, nullptr, 256, {},
        Engine::trace_backward, {}, {&fixed, 1});
    require(result.success && work(Engine::docking_forward) > before &&
                result.source_tile == fixed.tile && result.expanded == 2,
            "fixed-driver Docking did not finish at the reached anchor");
    expectPath(result.fragments, proposed);
    m.audit();
}

} // namespace routing_engines
