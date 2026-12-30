#include "Mesh.h"
#include "FastSearch.h"

namespace routing_engines
{
namespace
{

// Preserve a forward anchor's free LOCAL relay and prove its exact sink arrival.
// Called by case313() for an immediate and an occupied-Takeoff approach.
void checkLandingLocalTransit(bool farther_anchor)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, anchor{3, 4}, sink{6, 4};
    constexpr Coord first_relay_tile{4, 3}, second_relay_tile{5, 3};
    constexpr int anchor_dst = 42, bridge = 171, unused_dst = 63, terminal_dst = 71;
    auto task = connection(mesh, source, sink);
    Route expected{mesh.pin(source, output_local, true),
                   mesh.jump(source, anchor, output_local, anchor_dst, 1, true),
                   mesh.jump(anchor, farther_anchor ? first_relay_tile : sink,
                             unused_dst, terminal_dst, 2)};
    mesh.arc(anchor, CB_NODE_DST, anchor_dst, CB_NODE_LOCAL, bridge);
    mesh.arc(anchor, CB_NODE_LOCAL, bridge, CB_NODE_SRC, expected.back().jump);
    if (farther_anchor)
    {
        expected.push_back(mesh.jump(first_relay_tile, second_relay_tile, terminal_dst, terminal_dst));
        expected.push_back(mesh.jump(second_relay_tile, sink, terminal_dst, terminal_dst));
    }

    constexpr int entry_joint = 52, marked_joint = 37, pin_joint = 47;
    mesh.arc(sink, CB_NODE_DST, terminal_dst, CB_NODE_JOINT, entry_joint);
    mesh.arc(sink, CB_NODE_JOINT, entry_joint, CB_NODE_JOINT, marked_joint);
    mesh.arc(sink, CB_NODE_JOINT, marked_joint, CB_NODE_JOINT, pin_joint);
    mesh.arc(sink, CB_NODE_JOINT, pin_joint, CB_NODE_LOCAL, input_local);
    expected.push_back(mesh.pin(sink, input_local, false));
    mesh.finalize();

    auto &target = mesh.tile(sink);
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    pnr::RouteEndpoints::prepareBackwardTrace(index);
    const NodeMask pins = NodeMask{0, 1} << input_local;
    const auto reservations = packedInputJointReservations(target, task.to, task.to_port);
    target.cb.joint_busy.nodes.setBit(entry_joint);
    pnr::markJointDstDeadend(target, marked_joint, &index, nullptr, &reservations);
    target.cb.joint_busy.nodes.clearBit(entry_joint);
    require(target.cb.joint_dst_deadend.nodes.testBit(marked_joint),
            "the fixture did not learn a reverse JOINT mark before the lease was released");
    // Check Landing with the same hop bound, live relay leases and packed reservations.
    // Called for the occupied and released transit LOCAL.
    const auto ground = [&]
    {
        size_t allowance = 128;
        return pnr::visitLanding({target, pins, reservations},
            pnr::LandingAnchor{mesh.tile(anchor), anchor_dst},
            {.max_depth = farther_anchor ? 7 : 5, .index = &index, .expansions_left = &allowance,
                .forward_origin = farther_anchor ? &source : nullptr});
    };

    auto &anchor_tile = mesh.tile(anchor);
    anchor_tile.cb.local_busy.nodes.setBit(bridge);
    require(!ground().success, "reverse Landing used an occupied transit LOCAL");
    anchor_tile.cb.local_busy.nodes.clearBit(bridge);

    const auto proof = ground();
    require(proof.success, "reverse Landing could not follow the anchor's free DST-to-LOCAL-to-SRC");
    require(target.cb.joint_dst_deadend.nodes.testBit(marked_joint),
            "proving the exact arrival cleared its persistent JOINT mark");
    Route joined{expected[0], expected[1]};
    joined.insert(joined.end(), proof.fragments.begin(), proof.fragments.end());
    expectPath(joined, expected);
    mesh.store(task, std::move(joined));
    mesh.audit();
}

} // namespace

// Check the LOCAL relay and the farther exact arrival from an occupied Takeoff's anchor.
// Called by runRoutingEngineRegression() for 3.13_reverse_landing_through_local_transit.
void case313()
{
    checkLandingLocalTransit(false);
    checkLandingLocalTransit(true);
}

} // namespace routing_engines
