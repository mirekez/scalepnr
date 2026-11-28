#include "Mesh.h"

namespace routing_engines
{

// Enter bounded Grounding at five Tiles and join the exact reached DST.
// Used by 3.1_start_grounding_within_five.
void case31()
{
    Mesh m;
    const Coord start{0, 2}, outside{3, 2}, boundary{4, 2}, sink{9, 2};
    auto task = connection(m, start, sink);
    const auto proposed = m.line({start, outside, boundary, {4, 5}, {6, 5}, {7, 4}, sink});
    m.tile(outside).cb_type->dst_src[landing_node].jump.clearBit(proposed[2].jump);
    m.finalize();
    const auto before = work(Engine::docking_backward);
    Route route;
    require(!fixedTrace(m, task, outside, landing_node, route, true) &&
                work(Engine::docking_backward) == before,
            "ordinary Grounding expanded outside its square");
    require(fixedTrace(m, task, boundary, landing_node, route, true) &&
                work(Engine::docking_backward) > before,
            "Grounding refused its five-Tile boundary");
    expectPath(route, Route(proposed.begin() + 3, proposed.end()));
    fpga::releaseRouteLeases(route);

    const auto before_wrong_dst = work(Engine::docking_backward);
    require(!fixedTrace(m, task, boundary, background_dst, route, true) &&
                work(Engine::docking_backward) > before_wrong_dst,
            "Grounding accepted a different DST on the anchor Tile");
    m.audit();
}

} // namespace routing_engines
