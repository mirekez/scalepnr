#include "Mesh.h"
#include "FastSearch.h"

#include <algorithm>

namespace routing_engines
{

void case36()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, anchor{5, 4}, sink{8, 4};
    constexpr int sink_dst = 54, first_joint = 56, marked_joint = 41, final_joint = 42;
    auto task = connection(mesh, source, sink);
    mesh.jump(source, anchor, output_local, landing_node, 1, true);
    const auto last_jump = mesh.jump(anchor, sink, landing_node, sink_dst, 2);
    mesh.arc(sink, CB_NODE_DST, sink_dst, CB_NODE_JOINT, first_joint);
    mesh.arc(sink, CB_NODE_JOINT, first_joint, CB_NODE_JOINT, marked_joint);
    mesh.arc(sink, CB_NODE_JOINT, marked_joint, CB_NODE_JOINT, final_joint);
    mesh.arc(sink, CB_NODE_JOINT, final_joint, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    auto &target = mesh.tile(sink);
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    pnr::RouteEndpoints::prepareBackwardTrace(index);
    const NodeMask pins = NodeMask{0, 1} << input_local;
    const NodeMask reservations = packedInputJointReservations(target, task.to, task.to_port);
    const auto ground = [&](const NodeMask &reserved)
    {
        size_t allowance = 2000;
        return pnr::fastSearchToGroundingAnchor(mesh.tile(anchor), landing_node, {}, target, pins,
                                  1, ROUTE_DIAGNOSTIC_RADIUS, false, reserved, &index,
                                  false, false, &allowance);
    };
    // Check full Grounding from the physical anchor using the same one-hop allowance.
    // Called for the live lease, packed reservation and released predecessor.
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(source), NodeMask{0, 1} << output_local};
    const auto trace = [&](const NodeMask &reserved)
    {
        return pnr::traceBackwardToTakeoff(target, pins, source, index, {}, {},
            nullptr, nullptr, 256, {}, Engine::trace_backward, {}, {&fixed, 1}, {}, nullptr, reserved);
    };
    // Start Backward at the same sink LOCAL and prove the mapped driver Takeoff.
    // Called before and after the predecessor lease is released, and with a packed reservation.

    const auto before = target.cb;
    target.cb.joint_busy.nodes.setBit(first_joint);
    pnr::markJointDstDeadend(target, marked_joint, &index, nullptr, &reservations);
    require(target.cb.joint_dst_deadend.nodes.testBit(marked_joint),
            "the leased predecessor did not mark the reverse JOINT");
    require(!ground(reservations).success, "Grounding used a leased JOINT");
    require(!trace(reservations).success, "Backward Grounding used a leased JOINT");
    target.cb.restoreLeases(before);

    NodeMask reserved = reservations;
    reserved.setBit(marked_joint);
    require(!ground(reserved).success, "Grounding used a JOINT reserved for another input");
    require(!trace(reserved).success, "Backward Grounding used a reserved JOINT");
    const auto proof = ground(reservations);
    require(proof.success && !proof.fragments.empty(),
            "the learned JOINT hid a live path from the exact physical arrival");
    require(proof.fragments.front().jump == last_jump.jump &&
            proof.fragments.front().dst == sink_dst,
            "Grounding did not use the exact resolved landing");
    require(std::ranges::any_of(proof.fragments, [&](const Wire &wire)
        {
            return wire.from_node_type == CB_NODE_JOINT && wire.from_node == marked_joint &&
                   wire.to_node_type == CB_NODE_JOINT && wire.to_node == final_joint;
        }), "the selected proof did not cross the marked JOINT");
    const auto backward = trace(reservations);
    require(backward.success, "the marked JOINT hid a free physical ingress from Backward");
    require(std::ranges::any_of(backward.fragments, [&](const Wire &wire)
        {
            return wire.to == sink && wire.dst == sink_dst;
        }), "Backward did not use the exact physical arrival");
    // Verify the free physical arrival was used in the restored Backward route.
    // Called by any_of() to check each fragment.
    require(target.cb.joint_dst_deadend.nodes.testBit(marked_joint),
            "the exact proof removed the learned JOINT mark");
    mesh.audit();
}
// Recover a longer JOINT path from a physical Grounding arrival in both direction-switch cases.
// Called by runRoutingEngineRegression() for 3.6_grounding_rechecks_exact_arrival.

} // namespace routing_engines
