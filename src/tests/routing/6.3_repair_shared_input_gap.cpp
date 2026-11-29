#include "Mesh.h"

namespace routing_engines
{

// Reconnect an exact shared GAP in either binding order and preserve the retained island.
// Called by case63() for the owner-first and sibling-first controls.
static void repairSharedInput(bool sibling_first)
{
    Mesh mesh;
    const Coord source{1, 4}, first{4, 4}, cut{6, 3}, relay{6, 5}, island{7, 4}, sink{8, 4};
    auto task = connection(mesh, source, sink);
    auto &load = mesh.cell(sink, "second_consumer", {{"I0", false}});
    mesh.net(*task.from, "O", load, "I0", "request");
    auto sibling = mesh.task(*task.net, *task.from, load);
    sibling.fanout = true;
    const auto original = mesh.line({source, first, {4, 2}, cut, island, sink});
    const size_t binding = mesh.store(task, original);
    mesh.finalize();
    mesh.router.fanout_stage = true;
    require(mesh.router.routeFanoutTask(sibling), "could not share the original physical input");
    mesh.router.fanout_stage = false;
    const size_t other = task.net->findRouteBinding(sibling.from, sibling.to, "O", "I0", sibling.net_name).index;
    require(fpga::unrouteNetRoutesFromNodes({{task.net, binding}, {task.net, other}},
                {{cut, fpga::CB_NODE_SRC, original[4].jump}}, true), "could not cut the two shared bindings");
    require(fpga::hasRouteGaps(mesh.route(task)) && fpga::hasRouteGaps(mesh.route(sibling)),
            "both consumers must lose the common connection");
    mesh.tile(cut).cb_type->dst_src[landing_node].jump.clearBit(original[4].jump);

    Route expected(original.begin(), original.begin() + 4);
    expected.push_back(mesh.jump(cut, relay, landing_node, 42, 3));
    expected.push_back(mesh.jump(relay, island, 42, original[4].dst, 4));
    expected.insert(expected.end(), original.begin() + 5, original.end());
    mesh.finalize();
    const auto owns_island = [&]
    {
        const auto owners = fpga::findNetOwnersByNode(mesh.tile(island), fpga::CB_NODE_SRC,
                                                     original[5].jump);
        return std::ranges::any_of(owners, [&](const auto &owner)
        { return owner.net == task.net && owner.binding_index == binding; });
    };
    if (!sibling_first)
        require(owns_island(), "the first consumer must own its retained island before bridging");
    require(mesh.router.repairCutRoute(sibling_first ? sibling : task, sibling_first ? other : binding, true),
            "could not reconnect the exact GAP to the shared island");
    if (!sibling_first)
        require(owns_island(), "bridging the Gap transferred ownership of the untouched island");
    require(mesh.router.repairCutRoute(sibling_first ? task : sibling, sibling_first ? binding : other, true),
            "second consumer lost the repaired path");
    require(mesh.router.repair_restart_todo.empty(), "Repair requeued an already complete shared binding");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(sibling), expected);
    mesh.audit();
    require(fpga::unrouteNetRoute(*task.net, binding), "could not release the first repaired binding");
    expectPath(mesh.route(sibling), expected);
    mesh.audit();
}
// Exercise shared input repair in both binding orders.
// Called by runRoutingEngineRegression() for 6.3_repair_shared_input_gap.
void case63()
{
    repairSharedInput(false);
    repairSharedInput(true);
}
} // namespace routing_engines
