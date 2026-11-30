#include "Mesh.h"

namespace routing_engines
{

void case61DisconnectedNearby()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{1, 4}, start{4, 4}, finish{6, 4}, sink{8, 4};
    const Coord decoy{5, 5}, disconnected_ingress{6, 3};
    auto task = connection(mesh, source, sink);
    const auto original = mesh.line({source, start, finish, sink});
    const size_t binding = mesh.store(task, original);
    mesh.jump(start, decoy, landing_node, 100);
    for (int lane = 0; lane < 8; ++lane)
        for (int dst = 100; dst < 108; ++dst)
            mesh.jump(decoy, decoy, dst, 100 + lane, lane);
    mesh.jump(disconnected_ingress, finish, 203);
    mesh.cut(task, binding, start, original[2].jump);
    mesh.tile(start).cb_type->dst_src[landing_node].nodes.clearBit(original[2].jump);
    mesh.finalize();

    auto index = mesh.router.backwardDockingIndex(finish, 10);
    pnr::Docking::prepareBackwardTrace(index);
    const auto &trace = index.shared_cache ? index.shared_cache->trace : index.trace;
    const std::function<bool()> cancel;
    const std::function<void(Tile &)> audit_failure;
    const RepairGroundingPreemption grounding;
    const RepairIncomingSources incoming = [&](Coord at, CBNodeNameType type, int node,
                                                const RepairIncomingSourceVisitor &visit)
    {
        pnr::visitBackwardPhysicalSources(index, at, type, node, visit);
    };
    // Supply the resolved physical predecessors of each retained or free arrival.
    // Called by RouteRepair::run() through the incoming search callback.

    RouteRepair repair(*task.net, binding, cancel, 512, 20, audit_failure, grounding, incoming);
    const auto before = work(Engine::repair_full);
    require(!repair.run(&trace), "a disconnected GAP must keep its retained end");
    require(work(Engine::repair_full) - before < 64,
            "nearby free arrivals spent the GAP allowance outside the closed end component");
    require(hasRouteGaps(mesh.route(task)), "failed Repair released the retained binding");
    mesh.audit();
}
// Reject a free arrival inside the window when it cannot reach the retained GAP end.
// Called by runRoutingEngineRegression() for 6.1_repair_skips_disconnected_nearby_arrivals.
// Each decoy arrival needs its own Crossbar arcs to the physical departures.

} // namespace routing_engines
