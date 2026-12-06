#include "Mesh.h"
#include "FastSearch.h"

namespace routing_engines
{

void case310()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{2, 3}, relay{2, 5}, sink{6, 6}, decoy{6, 5}, far{6, 4};
    constexpr int relay_dst = 35, typed_dst = 277;
    auto task = connection(mesh, source, sink);
    const auto departure = mesh.jump(source, relay, output_local, relay_dst, 0, true);
    mesh.jump(relay, sink, relay_dst, typed_dst, 0);
    mesh.arc(sink, CB_NODE_DST, typed_dst, CB_NODE_JOINT, 52);
    mesh.arc(sink, CB_NODE_JOINT, 52, CB_NODE_JOINT, 37);
    mesh.arc(sink, CB_NODE_JOINT, 37, CB_NODE_JOINT, 17);
    mesh.arc(sink, CB_NODE_JOINT, 17, CB_NODE_LOCAL, input_local);
    for (int lane = 0; lane < 12; ++lane)
    {
        mesh.jump(far, decoy, 200 + lane, 100 + lane, lane);
        mesh.jump(decoy, sink, 100 + lane, 70 + lane, lane);
        mesh.arc(sink, CB_NODE_DST, 70 + lane, CB_NODE_LOCAL, input_local);
    }
    mesh.finalize();

    auto &target = mesh.tile(sink);
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    pnr::RouteEndpoints::prepareBackwardTrace(index);
    const NodeMask pins = NodeMask{0, 1} << input_local;
    const auto reservations = packedInputJointReservations(target, task.to, task.to_port);
    size_t allowance = 12;
    const auto proof = pnr::fastSearchToGroundingAnchor(
        mesh.tile(source), output_local, {}, target, pins, -1, ROUTE_DIAGNOSTIC_RADIUS,
        false, reservations, &index, true, false, &allowance);
    require(proof.success && proof.fragments.size() == 7 &&
                proof.fragments.front().from == source &&
                proof.fragments.front().jump == departure.jump &&
                proof.fragments[1].dst == typed_dst && proof.backward_pop_count <= 8,
            "reverse Grounding spent the short proof on disconnected compact arrivals");
    mesh.audit();
}
// Find the Map Reduce two-JUMP route before disconnected compact sink entries spend the budget.
// Called by runRoutingEngineRegression() for 3.10_reverse_grounding_filters_short_arrivals.
// Each decoy needs its own physical JUMPs and input arc to create a distinct reverse root.

} // namespace routing_engines
