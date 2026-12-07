#include "Mesh.h"
#include "FastSearch.h"
#include "RouteDump.h"

namespace routing_engines
{

namespace
{

void checkGroundingDetour(int detour, bool expected)
{
    using namespace fpga;
    Mesh mesh(12, 14);
    constexpr Coord source{1, 4}, anchor{5, 4}, sink{8, 4};
    const Coord turn{8, sink.y + detour};
    auto task = connection(mesh, source, sink);
    mesh.jump(source, anchor, output_local, landing_node, 1, true);
    const auto departure = mesh.jump(anchor, turn, landing_node, landing_node, 2);
    mesh.jump(turn, sink, landing_node, landing_node, 3);
    mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    auto &target = mesh.tile(sink);
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 14);
    pnr::RouteEndpoints::prepareBackwardTrace(index);
    const NodeMask pins = NodeMask{0, 1} << input_local;
    const auto reservations = packedInputJointReservations(target, task.to, task.to_port);
    size_t allowance = 2000;
    auto proof = pnr::fastSearchToGroundingAnchor(
        mesh.tile(anchor), landing_node, {}, target, pins, 2, ROUTE_DIAGNOSTIC_RADIUS,
        false, reservations, &index, false, false, &allowance);
    require(proof.success == expected, expected
        ? "reverse Grounding rejected a five-Tile detour"
        : "reverse Grounding joined through a six-Tile overshoot");
    if (expected)
    {
        require(proof.fragments.size() >= 4 && proof.fragments.front().jump == departure.jump &&
                    proof.fragments.front().to == turn,
                "reverse Grounding did not join the exact anchor through the boundary Tile");
        const auto &grounding = proof.fragments[proof.fragments.size() - 2];
        auto &jump = proof.fragments[proof.fragments.size() - 3];
        require(grounding.type == Wire::WIRE_CROSSBAR && grounding.jump < 0 &&
                    jump.dst == grounding.local && !grounding.dst_wire_name.empty(),
                "the proof did not end in a named compact Grounding");
        jump.dst_wire_name = grounding.dst_wire_name;
        const auto arrival = std::format("({},{})/{}", sink.x, sink.y,
                                         grounding.dst_wire_name.str());
        const auto nodes = pnr::routeTreeNodes(proof.fragments);
        require(std::ranges::count(nodes, arrival) == 1 &&
                    std::ranges::none_of(nodes, [](const std::string &node)
                    { return node.ends_with("/S-1"); }),
                "the route-tree audit reported a duplicate arrival or a fictitious departure");
    }

    mesh.audit();
}
// Check the Grounding approach boundary and the audit of a named compact arrival.
// Called by case38().

void checkShortTypedSuffix()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{5, 9}, anchor{5, 8}, first{5, 5}, second{5, 3}, sink{4, 3};
    constexpr int anchor_dst = 245, north_dst = 226, sink_dst = 3846, compact_dst = 70;
    auto task = connection(mesh, source, sink);
    mesh.jump(source, anchor, output_local, anchor_dst, 1, true);
    const auto departure = mesh.jump(anchor, first, anchor_dst, north_dst, 2);
    mesh.jump(first, second, north_dst, north_dst, 2);
    mesh.jump(second, sink, north_dst, sink_dst, 2);
    mesh.arc(sink, CB_NODE_DST, sink_dst, CB_NODE_JOINT, 20);
    mesh.arc(sink, CB_NODE_JOINT, 20, CB_NODE_JOINT, 6);
    mesh.arc(sink, CB_NODE_JOINT, 6, CB_NODE_JOINT, 21);
    mesh.arc(sink, CB_NODE_JOINT, 21, CB_NODE_LOCAL, input_local);

    mesh.jump({4, 4}, sink, 140, compact_dst, 3);
    mesh.arc(sink, CB_NODE_DST, compact_dst, CB_NODE_LOCAL, input_local);
    for (int lane = 0; lane < 12; ++lane)
    {
        mesh.jump({4, 5}, {4, 4}, 150 + lane, 140, lane);
        mesh.jump({4, 6}, {4, 5}, 170 + lane, 150 + lane, lane);
        mesh.jump({4, 7}, {4, 6}, 190 + lane, 170 + lane, lane);
        mesh.jump({4, 8}, {4, 7}, 210 + lane, 190 + lane, lane);
    }
    mesh.finalize();

    auto &target = mesh.tile(sink);
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    pnr::RouteEndpoints::prepareBackwardTrace(index);
    const NodeMask pins = NodeMask{0, 1} << input_local;
    const auto reservations = packedInputJointReservations(target, task.to, task.to_port);
    size_t allowance = 40;
    const auto proof = pnr::fastSearchToGroundingAnchor(
        mesh.tile(anchor), anchor_dst, {}, target, pins, -1, ROUTE_DIAGNOSTIC_RADIUS,
        false, reservations, &index, false, false, &allowance);
    require(proof.success && proof.fragments.size() == 8 &&
                proof.fragments.front().jump == departure.jump &&
                proof.fragments[2].dst == sink_dst,
            "compact detours exhausted Grounding before its short typed suffix");
    mesh.audit();
}
// Recover the FIFO Stream suffix despite a wide compact branch at the same sink.
// Called by case38().
// Install the separate physical lanes individually to give the decoy its real fan-in.

} // namespace

void case38()
{
    checkGroundingDetour(fpga::ROUTE_DIRECTION_SWITCH_DISTANCE, true);
    checkGroundingDetour(fpga::ROUTE_DIRECTION_SWITCH_DISTANCE + 1, false);
    checkShortTypedSuffix();
}
// Exercise short typed Grounding and the five-Tile overshoot limit.
// Called by runRoutingEngineRegression() for 3.8_reverse_search_short_grounding.

} // namespace routing_engines
