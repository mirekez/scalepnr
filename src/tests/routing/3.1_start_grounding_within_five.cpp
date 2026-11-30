#include "Mesh.h"

#include <array>

namespace routing_engines
{

enum class MiddleJoint
{
    free,
    reserved,
    occupied,
};

// Ground through three consecutive JOINTs only while the entire chain is usable.
// Called by case31() for each independent middle JOINT state.
static void groundThroughThreeJoints(MiddleJoint state)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{2, 5}, anchor{3, 5}, sink{4, 5};
    const auto takeoff = mesh.jump(source, anchor, output_local, landing_node, 0, true);
    constexpr int departure_joint = 48;
    const auto hop = mesh.jump(anchor, sink, landing_node, landing_node, 0, false,
                               departure_joint);
    const auto task = connection(mesh, source, sink);
    constexpr int first = 51, middle = 36, last = 14;
    mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_JOINT, first);
    mesh.arc(sink, CB_NODE_JOINT, first, CB_NODE_JOINT, middle);
    mesh.arc(sink, CB_NODE_JOINT, middle, CB_NODE_JOINT, last);
    mesh.arc(sink, CB_NODE_JOINT, last, CB_NODE_JOINT, middle);
    mesh.arc(sink, CB_NODE_JOINT, last, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    auto &target = mesh.tile(sink);
    const auto before = target.cb.joint_busy.nodes;
    NodeMask pins, reserved;
    pins.setBit(input_local);
    const auto dock = [&](const NodeMask &blocked)
    {
        size_t budget = 24;
        return pnr::dockGrounding(mesh.tile(anchor), landing_node, {}, target, pins,
                                  5, 5, false, blocked, nullptr, false, false, &budget);
    };
    if (state == MiddleJoint::reserved)
    {
        reserved.setBit(middle);
        require(!dock(reserved).success, "reserved middle JOINT used for Grounding");
        return;
    }
    if (state == MiddleJoint::occupied)
    {
        target.cb.joint_busy.nodes.setBit(middle);
        require(!dock({}).success && target.cb.joint_busy.nodes.testBit(middle),
                "Grounding used or released an occupied middle JOINT");
        return;
    }

    const auto route = dock({});
    require(route.success && route.fragments.size() == 6, "long Grounding chain was omitted");
    const auto &path = route.fragments;
    require(path[0].jump == hop.jump && path[0].dst == landing_node &&
            path[0].joint == departure_joint &&
            path[1].from_node == landing_node && path[1].to_node == first &&
            path[2].from_node == first && path[2].to_node == middle &&
            path[3].from_node == middle && path[3].to_node == last &&
            path[4].from_node == last && path[4].to_node == input_local &&
            path.back().type == Wire::WIRE_TILE_PIN && path.back().local == input_local,
            "Grounding must return the exact physical jump and every sink Crossbar arc");
    require(target.cb.joint_busy.nodes == before, "Grounding left a branch leased");
    const auto same_crossbar = pnr::dockGrounding(target, landing_node, {}, target, pins);
    require(same_crossbar.success && same_crossbar.fragments.size() == 5,
            "a blocked departure hid typed Grounding on the anchor Crossbar");
    Route traced;
    require(fixedTrace(mesh, task, anchor, landing_node, traced, true),
            "forward trace failed to enter multi-JOINT full Grounding");
    fpga::releaseRouteLeases(traced);
    Route complete{mesh.pin(source, output_local, true), takeoff};
    complete.insert(complete.end(), path.begin(), path.end());
    mesh.store(task, std::move(complete));
    mesh.audit();
}
// Check a free bridged departure and direct Grounding through a three-JOINT chain.
// Called by case31() for adjacent-Tile and same-Crossbar Grounding.

static void groundTypedAcrossTwoRelays()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{1, 4}, first_relay{2, 4}, second_relay{3, 4}, sink{4, 4};
    const auto task = connection(mesh, source, sink);
    const auto takeoff = mesh.jump(source, first_relay, output_local, landing_node, 0, true);
    const auto first_hop = mesh.jump(first_relay, second_relay, landing_node);
    const auto last_hop = mesh.jump(second_relay, sink, landing_node);
    constexpr std::array joints{15, 16, 17, 18, 19};
    mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_JOINT, joints.front());
    for (size_t i = 1; i < joints.size(); ++i)
        mesh.arc(sink, CB_NODE_JOINT, joints[i - 1], CB_NODE_JOINT, joints[i]);
    mesh.arc(sink, CB_NODE_JOINT, joints.back(), CB_NODE_LOCAL, input_local);
    mesh.finalize();

    NodeMask pins;
    pins.setBit(input_local);
    size_t allowance = 8;
    const auto docked = pnr::dockGrounding(mesh.tile(source), output_local, {},
        mesh.tile(sink), pins, 5, 5, false, {}, nullptr, true, false, &allowance);
    require(docked.success && allowance > 0,
            "the typed two-relay join exhausted the allowance");
    expectPath(docked.fragments, {takeoff, first_hop, last_hop,
                                  mesh.pin(sink, input_local, false)});
    Route route{mesh.pin(source, output_local, true)};
    route.insert(route.end(), docked.fragments.begin(), docked.fragments.end());
    mesh.store(task, std::move(route));
    for (int joint : joints)
        require(mesh.tile(sink).cb.joint_busy.nodes.testBit(joint),
                "the two-relay route omitted a terminal JOINT lease");
    mesh.audit();
}
// Join a source anchor through two relays to a typed Grounding.
// Called by case31() before the compact Grounding cases.
// The loops create ordered arcs and check the independent lease for each JOINT.

void case31()
{
    groundThroughThreeJoints(MiddleJoint::reserved);
    groundThroughThreeJoints(MiddleJoint::occupied);
    groundThroughThreeJoints(MiddleJoint::free);
    groundTypedAcrossTwoRelays();
    Mesh m;
    const Coord start{0, 2}, outside{3, 2}, boundary{4, 2}, sink{9, 2};
    auto task = connection(m, start, sink);
    const auto proposed = m.line({start, outside, boundary, {4, 5}, {6, 5}, {7, 4}, sink});
    m.tile(outside).cb_type->dst_src[landing_node].nodes.clearBit(proposed[2].jump);
    const auto &relay = proposed[5];
    constexpr int free_joint = background_joint + 1;
    m.tile(relay.from).cb_type->dst_src[landing_node].nodes.clearBit(relay.jump);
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
                work(Engine::docking_backward) == before_wrong_dst,
            "a saturated anchor DST started an unproductive reverse search");
    m.audit();
}
// Check the Grounding window, exact anchor DST and occupied departures.
// Called by runRoutingEngineRegression() for 3.1_start_grounding_within_five.

} // namespace routing_engines
