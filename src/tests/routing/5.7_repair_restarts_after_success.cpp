#include "Mesh.h"

namespace routing_engines
{

void case57()
{
    using namespace fpga;
    Mesh mesh;
    auto trunk = connection(mesh, {1, 3}, {7, 3});
    auto &load = mesh.cell({7, 5}, "second_load", {{"I0", false}});
    mesh.net(*trunk.from, "O", load, "I0", "victim");
    auto branch = mesh.task(*trunk.net, *trunk.from, load);
    const auto trunk_path = mesh.line({{1, 3}, {2, 3}, {3, 3}, {5, 3}, {7, 3}});
    const auto branch_path = mesh.line({{1, 3}, {2, 4}, {3, 5}, {5, 5}, {7, 5}});
    const size_t trunk_binding = mesh.store(trunk, trunk_path);
    const size_t branch_binding = mesh.store(branch, branch_path);
    auto first_request = connection(mesh, {2, 1}, {5, 1});
    auto second_request = connection(mesh, {2, 6}, {5, 6});
    const auto first_path = mesh.line({{2, 1}, {5, 1}});
    const auto second_path = mesh.line({{2, 6}, {5, 6}});
    mesh.store(first_request, first_path);
    mesh.store(second_request, second_path);
    mesh.router.resetRouteProgressWatchdog(
        pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX, "Moving Trunks", 0, 60, 10);
    mesh.router.moving_stage = mesh.router.moving_trunks_stage = true;

    // Release each branch in a separate Repair call with its own completed requester.
    const auto exhaust = [&](Task &request, const Task &victim, size_t binding,
                             const Wire &hop, const Task &survivor, const Route &surviving_path)
    {
        mesh.cut(victim, binding, hop.from, hop.jump);
        mesh.tile(hop.from).cb_type->dst_src[hop.local].nodes.clearBit(hop.jump);
        mesh.finalize();
        pnr::RouteDesign::BlockingRouteRepair repair(mesh.router, request, true);
        mesh.router.rememberCutRoute(*victim.net, binding);
        require(repair.finish(true), "an exhausted Repair stopped its completed requester");
        expectPath(mesh.route(survivor), surviving_path);
        const auto &queued = mesh.router.repair_restart_todo;
        require(mesh.router.routeTaskIsComplete(survivor) && queued.size() == 1 && queued.front().fanout &&
                    pnr::route_detail::sameRouteTask(queued.front(), victim),
                "Repair must preserve the completed load and queue only the cut binding");
        mesh.audit();
        mesh.arc(hop.from, CB_NODE_DST, hop.local, CB_NODE_SRC, hop.jump);
        mesh.finalize();
    };
    // Queue the cut connection after its blocking Repair fails and verify the surviving route.
    // Called by case57() before rebuilding either victim binding.

    const auto rebuild = [&]
    {
        std::vector<Task> moving_retries;
        const auto result =
            mesh.router.routeRepairRestarts("Moving Trunks", 5, true, nullptr, moving_retries);
        require(!result.failed && result.attempted == 1 && result.completed == 1, "the cut binding did not finish its single retry");
        expectPath(mesh.route(trunk), trunk_path);
        expectPath(mesh.route(branch), branch_path);
        mesh.audit();
    };
    // Dispatch the current restart batch and verify both loads keep their original paths.
    // Called by case57() after each failed cut.

    exhaust(first_request, trunk, trunk_binding, trunk_path[3], branch, branch_path);
    rebuild();
    exhaust(second_request, branch, branch_binding, branch_path[3], trunk, trunk_path);
    rebuild();
    expectPath(mesh.route(first_request), first_path);
    expectPath(mesh.route(second_request), second_path);
}
// Retry each of two successive cuts while the other binding remains complete.
// Called by runRoutingEngineRegression() for 5.7_repair_restarts_after_success.

} // namespace routing_engines
