#include "Mesh.h"

namespace routing_engines
{

namespace
{

void checkRetainedIngressVisits(bool prefix_revisits_entrance, bool direct_exit)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{3, 6}, start{4, 5}, relay{5, 6}, finish{5, 5}, sink{6, 5};
    const Coord earlier{3, 5}, earlier_exit{4, 6};
    constexpr int earlier_dst = 41, earlier_exit_dst = 42, return_dst = 43, relay_dst = 44;
    auto task = connection(mesh, source, sink);
    Route prefix{mesh.pin(source, output_local, true)};
    if (prefix_revisits_entrance)
    {
        prefix.push_back(mesh.jump(source, start, output_local, earlier_dst, 1, true));
        prefix.push_back(mesh.jump(start, earlier_exit, earlier_dst, earlier_exit_dst, 2));
    }
    else
        prefix.push_back(mesh.jump(source, earlier, output_local, earlier_dst, 1, true));
    prefix.push_back(prefix_revisits_entrance
        ? mesh.jump(earlier_exit, start, earlier_exit_dst, landing_node, 3)
        : mesh.jump(earlier, start, earlier_dst, landing_node, 3));

    const auto original_exit = mesh.jump(start, finish, landing_node, landing_node, 1);
    const auto retained_tail = mesh.jump(finish, sink, landing_node);
    Route original(prefix);
    original.insert(original.end(), {original_exit, retained_tail});
    mesh.ground(original, sink, landing_node);
    const size_t binding = mesh.store(task, original);

    const auto departure = mesh.jump(start, relay, landing_node, relay_dst, 2);
    const auto return_to_start = mesh.jump(relay, start, relay_dst, return_dst, 1);
    const auto new_exit = mesh.jump(start, finish, return_dst, landing_node, 1);
    mesh.cut(task, binding, start, original_exit.jump);
    if (!direct_exit)
        mesh.tile(start).cb_type->dst_src[landing_node].nodes.clearBit(original_exit.jump);
    mesh.finalize();

    auto index = mesh.router.backwardDockingIndex(finish, 10);
    const RepairIncomingSources incoming = [&](Coord at, CBNodeNameType kind, int node,
                                               const RepairIncomingSourceVisitor &visit)
    {
        pnr::visitBackwardPhysicalSources(index, at, kind, node, visit);
    };
    // Use the exact physical incoming index for the retained destination.
    // Called by RouteRepair::run() during the last-hop check and backward search.
    const Route cut = mesh.route(task);
    const auto expanded = work(Engine::repair_fast) + work(Engine::repair_full);
    const bool repaired = repairNetRouteGaps(*task.net, binding, {}, 128, 20, {}, {}, incoming);
    if (direct_exit)
    {
        require(repaired, "Repair discarded the last SRC reachable from the starting DST");
        expectPath(mesh.route(task), original);
    }
    else if (prefix_revisits_entrance)
    {
        require(!repaired, "Repair exceeded the retained route's Tile visit limit");
        require(work(Engine::repair_fast) + work(Engine::repair_full) == expanded,
                "Repair searched despite the only terminal ingress requiring a third Tile visit");
        expectPath(mesh.route(task), cut);
    }
    else
    {
        require(repaired, "Repair rejected the remaining visit to the terminal ingress Tile");
        Route expected(prefix);
        expected.insert(expected.end(), {departure, return_to_start, new_exit});
        expected.insert(expected.end(), original.end() - 3, original.end());
        expectPath(mesh.route(task), expected);
    }
    mesh.audit();
}
// Verify that the remaining Tile visit determines whether the terminal ingress is reachable.
// Called by case62RetainedIngressVisits() for the saturated and available approaches.

} // namespace

void case62RetainedIngressVisits()
{
    checkRetainedIngressVisits(true, false);
    checkRetainedIngressVisits(false, false);
    checkRetainedIngressVisits(true, true);
}
// Check the exact retained last hop with and without an earlier visit to its source Tile.
// Called by runRoutingEngineRegression() for 6.2_repair_checks_retained_ingress_visits.

} // namespace routing_engines
