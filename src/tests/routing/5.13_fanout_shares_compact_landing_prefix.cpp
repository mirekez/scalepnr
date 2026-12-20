#include "Mesh.h"
#include "RoutePreemption.h"
#include "RouteTreeAudit.h"

namespace routing_engines
{

void case513()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(12, 10);
    constexpr Coord driver{2, 4}, sink{8, 4};
    constexpr int shared_joint = 19, leaf_joint = 5;
    auto original_task = connection(mesh, driver, sink);
    auto &sibling = mesh.cell(sink, "shorter_sink", {{"I1", false}});
    mesh.net(*original_task.from, "O", sibling, "I1", "request");
    auto task = mesh.task(*original_task.net, *original_task.from, sibling, "I1");
    task.fanout = true;
    mesh.arc(sink, CB_NODE_DST, anchor_node, CB_NODE_JOINT, shared_joint);
    mesh.arc(sink, CB_NODE_JOINT, shared_joint, CB_NODE_JOINT, leaf_joint);
    mesh.arc(sink, CB_NODE_JOINT, leaf_joint, CB_NODE_LOCAL, input_local);
    mesh.arc(sink, CB_NODE_JOINT, shared_joint, CB_NODE_LOCAL, secondary_local);

    const auto flight = mesh.jump(driver, sink, output_local, anchor_node, 0, true);
    Wire long_terminal;
    long_terminal.from = long_terminal.to = sink;
    long_terminal.local = anchor_node;
    long_terminal.pos = ROUTE_POS_TRANSIT;
    long_terminal.joint = leaf_joint;
    long_terminal.joint2 = shared_joint;
    const Route original{mesh.pin(driver, output_local, true), flight,
                         long_terminal, mesh.pin(sink, input_local, false)};
    mesh.finalize();
    const auto binding = mesh.store(original_task, original);
    auto &router = mesh.router;
    router.fanout_stage = router.complete_routes_only = true;
    router.route_progress_stage = FANOUT_STAGE_INDEX;
    require(router.routeFanoutTask(task, 0), "the shorter Fanout did not share the compact Landing prefix");
    const auto &joined = mesh.route(task);
    Route shorter = original;
    shorter[2].joint = shared_joint;
    shorter[2].joint2 = -1;
    shorter.back() = mesh.pin(sink, secondary_local, false);
    expectPath(joined, shorter);
    require(joined[joined.size() - 2].joint == shared_joint &&
            joined[joined.size() - 2].joint2 == -1 &&
            joined.back().local == secondary_local,
            "the shorter Fanout did not branch from the first JOINT");
    require(!malformedRouteTree(*task.net, false), "the shared first JOINT was counted as two drivers");
    auto &parent = original_task.to->wires.front();
    ++parent[2].local;
    require(malformedRouteTree(*task.net, false), "two DSTs driving one JOINT were accepted");
    --parent[2].local;
    mesh.audit();

    fpga::unrouteNetRoute(*original_task.net, binding);
    require(router.routeTaskIsComplete(task) && mesh.tile(sink).cb.joint_busy.nodes.testBit(shared_joint) &&
            !mesh.tile(sink).cb.joint_busy.nodes.testBit(leaf_joint), "removing the long branch released a shared lease");
    mesh.audit();

    original_task.fanout = true;
    require(router.routeFanoutTask(original_task, 0), "the longer Fanout could not reuse the shorter prefix");
    const auto &restored = mesh.route(original_task);
    expectPath(restored, original);
    require(restored[restored.size() - 2].joint == leaf_joint &&
                restored[restored.size() - 2].joint2 == shared_joint &&
                router.route_stats.preempt_success == 0,
            "the longer Fanout took a different Landing path or displaced its sibling");
    require(!malformedRouteTree(*task.net, false), "restoring the long branch duplicated its shared JOINT");
    mesh.audit();

    const auto shorter_binding = task.net->findRouteBinding(
        task.from, task.to, task.from_port, task.to_port, task.net_name).index;
    fpga::unrouteNetRoute(*task.net, shorter_binding);
    require(router.routeTaskIsComplete(original_task) &&
                mesh.tile(sink).cb.joint_busy.nodes.testBit(shared_joint) &&
                mesh.tile(sink).cb.joint_busy.nodes.testBit(leaf_joint) &&
                !mesh.tile(sink).isPinNodeLeased(secondary_local),
            "removing the shorter branch changed the longer branch's leases");
    mesh.audit();
}
// Reuse the first JOINT of a compact Landing and preserve both branches through teardown.
// Called by runRoutingEngineRegression() for 5.13_fanout_shares_compact_landing_prefix.

} // namespace routing_engines
