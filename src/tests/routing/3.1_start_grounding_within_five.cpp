#include "Mesh.h"

namespace routing_engines
{

// Ground to the exact reached DST through a free JOINT despite an earlier disconnected sink entry.
// Used by 3.1_start_grounding_within_five.
void case31()
{
    Mesh m;
    const Coord start{0, 2}, outside{3, 2}, boundary{4, 2}, sink{9, 2};
    auto task = connection(m, start, sink);
    const auto proposed = m.line({start, outside, boundary, {4, 5}, {6, 5}, {7, 4}, sink});
    m.tile(outside).cb_type->dst_src[landing_node].jump.clearBit(proposed[2].jump);
    const auto &relay = proposed[5];
    constexpr int free_joint = background_joint + 1;
    m.tile(relay.from).cb_type->dst_src[landing_node].jump.clearBit(relay.jump);
    m.arc(relay.from, fpga::CB_NODE_DST, landing_node, fpga::CB_NODE_JOINT, background_joint);
    m.arc(relay.from, fpga::CB_NODE_JOINT, background_joint, fpga::CB_NODE_SRC, relay.jump);
    m.arc(relay.from, fpga::CB_NODE_DST, landing_node, fpga::CB_NODE_JOINT, free_joint);
    m.arc(relay.from, fpga::CB_NODE_JOINT, free_joint, fpga::CB_NODE_SRC, relay.jump);
    constexpr int disconnected_dst = 1;
    m.jump({8, 1}, {8, 2}, disconnected_dst, disconnected_dst);
    m.jump({8, 2}, sink, disconnected_dst, disconnected_dst);
    m.arc(sink, fpga::CB_NODE_DST, disconnected_dst, fpga::CB_NODE_LOCAL, input_local);
    m.finalize();

    NodeMask inputs;
    inputs.setBit(input_local);
    constexpr size_t limit = 3;
    size_t allowance = limit;
    const auto short_join = pnr::dockGrounding(m.tile({4, 5}), landing_node, {},
        m.tile(sink), inputs, 5, 5, false, {}, nullptr, false, false, &allowance);
    require(short_join.success && allowance < limit &&
                size_t(short_join.backward_pop_count) == limit - allowance,
            "a disconnected sink entry exhausted the budget before the three-jump join");
    expectPath(short_join.fragments, Route(proposed.begin() + 4, proposed.end()));

    const auto grounded = pnr::dockGrounding(m.tile(boundary), landing_node, {},
                                           m.tile(sink), inputs);
    require(grounded.success, "reverse Grounding missed an alternate free relay JOINT");
    expectPath(grounded.fragments, Route(proposed.begin() + 3, proposed.end()));
    require(grounded.fragments[2].joint == free_joint,
            "reverse Grounding did not use the free relay JOINT");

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
