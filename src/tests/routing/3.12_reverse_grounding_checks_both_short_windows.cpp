#include "Mesh.h"

namespace routing_engines
{

void case312()
{
    using namespace fpga;
    Mesh mesh(16, 12);
    constexpr Coord anchor{3, 8}, relay{9, 3}, sink{13, 5};
    constexpr int relay_dst = 36, terminal_dst = 277;
    auto task = connection(mesh, anchor, sink);
    mesh.jump(anchor, relay, landing_node, relay_dst);
    mesh.jump(relay, sink, relay_dst, terminal_dst);
    mesh.arc(sink, CB_NODE_DST, terminal_dst, CB_NODE_JOINT, 21);
    mesh.arc(sink, CB_NODE_JOINT, 21, CB_NODE_LOCAL, input_local);

    constexpr Coord decoy_start{11, 4}, decoy_relay{12, 4};
    for (int lane = 0; lane < 12; ++lane)
    {
        mesh.jump(decoy_start, decoy_relay, 200 + lane, 100 + lane, lane);
        mesh.jump(decoy_relay, sink, 100 + lane, 70 + lane, lane);
        mesh.arc(sink, CB_NODE_DST, 70 + lane, CB_NODE_LOCAL, input_local);
    }
    mesh.finalize();

    auto &target = mesh.tile(sink);
    const int radius = mesh.device.size_width;
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, radius);
    const auto reservations = packedInputJointReservations(target, task.to, task.to_port);
    const NodeMask pins = NodeMask{0, 1} << input_local;
    size_t allowance = 12;
    const auto proof = pnr::fastSearchToGroundingAnchor(mesh.tile(anchor), landing_node, {},
        target, pins, 2, radius, false, reservations, &index, false, false,
        &allowance);
    require(proof.success && allowance != 0,
            "short Grounding exhausted its allowance before reaching the sink LOCAL");
    require(proof.fragments.size() >= 3 && proof.fragments.front().from == anchor &&
                proof.fragments.front().to == relay && proof.fragments[1].dst == terminal_dst &&
                proof.fragments.back().local == input_local,
            "short Grounding returned a different relay or sink entry");
    mesh.audit();
}
// Check an exact two-JUMP Grounding with the intermediate Tile inside the sink window.
// Called by runRoutingEngineRegression() for 3.12_reverse_grounding_checks_both_short_windows.
// Each decoy needs its own physical JUMPs and terminal arc to compete for the same budget.

} // namespace routing_engines
