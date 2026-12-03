#include "Mesh.h"

namespace routing_engines
{
namespace
{

void checkLastIslandVisit(bool retain_second_visit)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{1, 4}, cut{2, 4}, old_landing{3, 4};
    const Coord island{4, 4}, tail_relay{4, 5}, detour{5, 5}, sink{5, 4};
    constexpr int wrong_dst = 41, tail_dst = 42, detour_dst = 43;
    const auto task = connection(mesh, source, sink);
    const auto opening = mesh.jump(source, cut, output_local, landing_node, 0, true);
    const auto cut_exit = mesh.jump(cut, old_landing, landing_node);
    Route original{mesh.pin(source, output_local, true), opening, cut_exit,
                   mesh.jump(old_landing, island, landing_node)};
    if (retain_second_visit)
    {
        original.push_back(mesh.jump(island, tail_relay, landing_node));
        original.push_back(mesh.jump(tail_relay, island, landing_node, tail_dst));
    }
    original.push_back(mesh.jump(island, sink, retain_second_visit ? tail_dst : landing_node));
    mesh.ground(original, sink, landing_node);
    const auto binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, cut_exit.jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(cut_exit.jump);

    CBType::ResolvedJump landing;
    landing.delta = island - source;
    landing.target_tile_coord = true;
    landing.target_cb_type_id = mesh.tile(island).cb_type->type_id;
    landing.dsts.nodes.setBit(wrong_dst);
    mesh.tile(source).cb_type->dst_by_src[opening.jump].push_back(landing);
    const auto leave = mesh.jump(island, detour, wrong_dst, detour_dst, 2);
    const auto reenter = mesh.jump(detour, island, detour_dst, landing_node, 2);
    mesh.finalize();
    auto index = mesh.router.backwardDockingIndex(island, 10);
    const RepairIncomingSources incoming = [&](Coord at, CBNodeNameType kind, int node,
                                               const RepairIncomingSourceVisitor &visit)
    {
        pnr::visitBackwardPhysicalSources(index, at, kind, node, visit);
    };
    // Supply the exact physical sources of the retained island DST.
    // Called by the forward GAP check and the reverse Repair search.
    const auto start_work = work(Engine::repair_fast) + work(Engine::repair_full);
    const bool repaired = repairNetRouteGaps(*task.net, binding, {}, 256, 20, {}, {}, incoming);
    const auto &result = mesh.route(task);
    if (retain_second_visit)
    {
        require(!repaired && hasRouteGaps(result), "Repair entered the retained island a third time");
        require(work(Engine::repair_fast) + work(Engine::repair_full) - start_work == 1,
                "Repair expanded a wrong island DST with no remaining entrance");
    }
    else
    {
        require(repaired && isRouteComplete(result), "Repair lost an available second visit");
        auto first = opening;
        first.to = island;
        first.dst = wrong_dst;
        Route expected{original.front(), first, leave, reenter};
        expected.insert(expected.end(), original.begin() + 4, original.end());
        expectPath(result, expected);
    }
    mesh.audit();
}
// Verify that a wrong island DST cannot consume the entrance needed by a retained tail.
// Called by case62LastIslandVisit() with and without a second island visit in the retained tail.

} // namespace

void case62LastIslandVisit()
{
    checkLastIslandVisit(false);
    checkLastIslandVisit(true);
}
// Compare the same GAP detour with an available entrance and a retained second visit.
// Called by runRoutingEngineRegression() for 6.2_repair_keeps_last_island_visit.

} // namespace routing_engines
