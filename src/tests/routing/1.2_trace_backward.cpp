#include "Mesh.h"

namespace routing_engines
{

static void checkOccupiedReverseArrival()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, occupied_source{4, 4}, relay{6, 4}, sink{8, 4};
    constexpr int occupied_dst = 70, free_dst = 71, first_joint = 72, last_joint = 80;
    const auto task = connection(mesh, source, sink);
    const auto owner = connection(mesh, occupied_source, relay);
    Route owner_route{mesh.pin(occupied_source, output_local, true),
                      mesh.jump(occupied_source, relay, output_local, occupied_dst, 0, true)};
    mesh.ground(owner_route, relay, occupied_dst);

    const auto onward = mesh.jump(relay, sink, occupied_dst, landing_node, 0, false, first_joint);
    for (int joint = first_joint + 1; joint <= last_joint; ++joint)
    {
        mesh.arc(relay, CB_NODE_DST, joint == last_joint ? free_dst : occupied_dst, CB_NODE_JOINT, joint);
        mesh.arc(relay, CB_NODE_JOINT, joint, CB_NODE_SRC, onward.jump);
    }
    Route expected{mesh.pin(source, output_local, true),
                   mesh.jump(source, relay, output_local, free_dst, 0, true), onward};
    expected.back().local = free_dst;
    expected.back().joint = last_joint;
    mesh.ground(expected, sink, landing_node);
    mesh.finalize();
    mesh.store(owner, owner_route);

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    size_t blocked_probes = 0;
    auto traced = pnr::traceBackwardToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
        source, index, [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
        {
            choice.local = output_local;
            return tile.coord == source && src == expected[1].jump;
        }, {}, nullptr, nullptr, 32768, [&](Tile &tile)
        {
            if (tile.coord == occupied_source)
                ++blocked_probes;
            return true;
        });
    require(traced.success, "the leased reverse DST hid the available route");
    require(blocked_probes == 1, "checked the same leased reverse arrival through " +
            std::to_string(blocked_probes) + " JOINT chains");
    traced.fragments.insert(traced.fragments.begin(), expected.front());
    mesh.store(task, std::move(traced.fragments));
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(owner), owner_route);
    mesh.audit();
}
// Pass a leased DST with several equivalent internal paths and route through a free arrival.
// Called by case12() after checking the ordinary direct and typed reverse transit.
// Each test JOINT requires a pair of directed arcs to the common departure SRC.

static void checkEarlierIngressLimit()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{0, 4}, sink{9, 4}, isolated{9, 5};
    constexpr int long_arrival = 70, short_arrival = 71;
    const auto long_path = mesh.line({source, {1, 4}, {2, 4}, {3, 4}, {4, 4},
                                      {5, 4}, {6, 4}, {7, 4}, {8, 4}});
    mesh.jump({8, 4}, sink, landing_node, long_arrival);
    mesh.jump(isolated, sink, output_local, short_arrival, 0, true);
    mesh.arc(sink, CB_NODE_DST, long_arrival, CB_NODE_LOCAL, input_local);
    mesh.arc(sink, CB_NODE_DST, short_arrival, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    constexpr size_t ingress_limit = 6;
    size_t scan_work = 64;
    const auto result = pnr::traceBackwardToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
        source, index, [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
        {
            choice.local = output_local;
            return tile.coord == source && src == long_path[1].jump;
        }, {}, nullptr, nullptr, ingress_limit, {}, Engine::trace_backward, {}, {}, {},
        nullptr, {}, nullptr, {}, &scan_work);
    // Accept Takeoff only at the exact original driver.
    // Passed by checkEarlierIngressLimit() to traceBackwardToTakeoff().
    require(!result.success && scan_work > 0 && result.expanded > ingress_limit,
            "the trace did not spend one ingress limit and try the later ingress");
    require(result.expansion_limit_reached,
            "the later ingress hid the earlier unfinished reverse search");
    mesh.audit();
}
// Report incomplete work when an early ingress hits its limit and a later ingress exhausts naturally.
// Called by case12().

// Verify angle-ranked ingress and bounded handling of busy reverse arrivals.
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
    relay.cb_type->dst_src[landing_node].nodes.clearBit(proposed[3].jump);
    m.arc({4, 3}, CB_NODE_DST, landing_node, CB_NODE_LOCAL, 306);
    m.arc({4, 3}, CB_NODE_LOCAL, 306, CB_NODE_SRC, proposed[3].jump);
    m.ground(proposed, sink, landing_node);
    constexpr int off_angle_dst = 1;
    m.jump({9, 4}, sink, output_local, off_angle_dst, 0, true);
    m.arc(sink, CB_NODE_DST, off_angle_dst, CB_NODE_LOCAL, input_local);
    m.finalize();
    auto index = pnr::buildBackwardResolveIndex(m.device, sink, 10);
    const auto traced = pnr::traceBackwardToTakeoff(
        m.tile(sink), NodeMask{0, 1} << input_local, source, index,
        [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
        {
            choice.local = output_local;
            return tile.coord == source && src == proposed[1].jump;
        });
    require(traced.success && traced.expanded == 4,
            "reverse trace must try the aimed ingress before the lower-numbered detour");
    expectPath(traced.fragments, proposed);
    require(std::ranges::any_of(traced.fragments, [](const Wire &wire)
    {
        return wire.type == Wire::WIRE_ROUTE_EDGE && wire.to_node_type == CB_NODE_LOCAL &&
               wire.to_node == 306;
    }), "backward trace lost the LOCAL relay");
    m.audit();
    checkOccupiedReverseArrival();
    checkEarlierIngressLimit();
}

} // namespace routing_engines
