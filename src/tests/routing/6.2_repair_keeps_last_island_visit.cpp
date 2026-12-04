#include "Mesh.h"

namespace routing_engines
{
namespace
{

void checkLastIslandVisit(bool retain_third_visit)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{1, 4}, cut{2, 4}, island{4, 4};
    const Coord tail_relay{4, 5}, second_tail_relay{4, 3}, detour{5, 5}, sink{5, 4};
    constexpr int wrong_dst = 41, tail_dst = 42, detour_dst = 43, last_tail_dst = 44;
    const auto task = connection(mesh, source, sink);
    const auto opening = mesh.jump(source, cut, output_local, landing_node, 0, true);
    const auto cut_exit = mesh.jump(cut, island, landing_node);
    Route original{mesh.pin(source, output_local, true), opening, cut_exit,
                   mesh.jump(island, tail_relay, landing_node),
                   mesh.jump(tail_relay, island, landing_node, tail_dst)};
    if (retain_third_visit)
    {
        original.push_back(mesh.jump(island, second_tail_relay, tail_dst));
        original.push_back(mesh.jump(second_tail_relay, island, landing_node, last_tail_dst));
    }
    original.push_back(mesh.jump(island, sink, retain_third_visit ? last_tail_dst : tail_dst));
    mesh.ground(original, sink, landing_node);
    const auto binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, cut_exit.jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(cut_exit.jump);

    const auto wrong_arrival = mesh.jump(cut, island, landing_node, wrong_dst, 2);
    const auto leave = mesh.jump(island, detour, wrong_dst, detour_dst, 2);
    const auto reenter = mesh.jump(detour, island, detour_dst, landing_node, 2);
    mesh.finalize();
    auto index = mesh.router.backwardDockingIndex(island, 10);
    const RepairIncomingSources incoming = [&](Coord at, CBNodeNameType kind, int node,
                                               const RepairIncomingSourceVisitor &visit)
    {
        pnr::visitBackwardPhysicalSources(index, at, kind, node, visit);
    };
    // Supply the exact physical sources of each candidate island DST.
    // Called by the reverse Repair search.
    const bool repaired = repairNetRouteGaps(*task.net, binding, {}, 256, 20, {}, {}, incoming);
    const auto &result = mesh.route(task);
    if (retain_third_visit)
    {
        require(!repaired && hasRouteGaps(result), "Repair entered the retained island a fourth time");
        require(result[2].type == Wire::WIRE_GAP && result[2].from == cut &&
                    result[2].from_node_type == CB_NODE_DST && result[2].from_node == landing_node &&
                    result[2].to == island && result[2].to_node_type == CB_NODE_SRC &&
                    result[2].to_node == original[3].jump,
                "Repair changed the retained DST or SRC at the failed GAP");
        require(result[3].type == Wire::WIRE_ROUTE_EDGE && result[3].from == island &&
                    result[3].from_node_type == CB_NODE_SRC && result[3].from_node == original[3].jump &&
                    result[3].to == tail_relay && result[3].to_node == original[3].dst,
                "Repair lost the retained island departure");
        require(!mesh.tile(island).cb.dst_busy.nodes.testBit(wrong_dst) &&
                    !mesh.tile(detour).cb.dst_busy.nodes.testBit(detour_dst),
                "Failed Repair left a lease on the wrong arrival or its detour");
    }
    else
    {
        require(repaired && isRouteComplete(result), "Repair lost an available third visit");
        Route expected{original.front(), opening, wrong_arrival, leave, reenter};
        expected.insert(expected.end(), original.begin() + 3, original.end());
        expectPath(result, expected);
    }
    mesh.audit();
}
// Verify that a wrong island DST cannot consume the entrance needed to reach the retained SRC.
// Called by case62LastIslandVisit() with one or two island returns in the retained tail.

} // namespace

void case62LastIslandVisit()
{
    checkLastIslandVisit(false);
    checkLastIslandVisit(true);
}
// Compare the same GAP detour when a third entrance completes the route and when a fourth would be needed.
// Called by runRoutingEngineRegression() for 6.2_repair_keeps_last_island_visit.

} // namespace routing_engines
