#include "Mesh.h"

namespace routing_engines
{

// Check that Fanouts keeps a binding cut again on the same-stage Repair queue.
// Called by case57() to exercise two drivers competing for one destination ingress.
static void checkCompetingRestarts()
{
    using namespace fpga;
    Mesh mesh;
    const Coord fork{4, 4}, relay{5, 4}, first_sink{6, 3}, second_sink{6, 5};
    constexpr int second_arrival = landing_node + 1, contested_dst = 80;
    auto first_trunk = connection(mesh, {1, 3}, {7, 2});
    auto second_trunk = connection(mesh, {1, 5}, {7, 6});
    const auto first_path = mesh.line({{1, 3}, fork, {7, 2}});
    Route second_path{mesh.pin({1, 5}, output_local, true),
                      mesh.jump({1, 5}, fork, output_local, second_arrival, 2, true),
                      mesh.jump(fork, {7, 6}, second_arrival, landing_node, 2)};
    mesh.ground(second_path, {7, 6}, landing_node);
    mesh.store(first_trunk, first_path);
    mesh.store(second_trunk, second_path);

    auto &first_load = mesh.cell(first_sink, "first_load", {{"I0", false}});
    auto &second_load = mesh.cell(second_sink, "second_load", {{"I0", false}});
    mesh.net(*first_trunk.from, "O", first_load, "I0", "first_signal");
    mesh.net(*second_trunk.from, "O", second_load, "I0", "second_signal");
    auto first = mesh.task(*first_trunk.net, *first_trunk.from, first_load);
    auto second = mesh.task(*second_trunk.net, *second_trunk.from, second_load);
    first.fanout = second.fanout = true;
    Route first_branch{first_path[0], first_path[1], mesh.jump(fork, relay, landing_node, contested_dst, 5),
                       mesh.jump(relay, first_sink, contested_dst)};
    mesh.ground(first_branch, first_sink, landing_node);
    mesh.jump(fork, relay, second_arrival, contested_dst, 5);
    mesh.jump(relay, second_sink, contested_dst);
    Route second_grounding;
    mesh.ground(second_grounding, second_sink, landing_node);
    mesh.finalize();

    mesh.router.fanout_stage = true;
    mesh.router.resetRouteProgressWatchdog(
        pnr::route_detail::FANOUT_STAGE_INDEX, "Fanouts routing", 0, 60, 10);
    require(mesh.router.routeFanoutTask(first), "the first branch could not lease the contested jump");
    expectPath(mesh.route(first), first_branch);
    mesh.router.route_preemption_enabled = mesh.router.fanout_preemption_enabled = true;
    mesh.router.repair_restart_todo.push_back(second);
    std::vector<Task> source_retries;
    auto &deferred = mesh.router.moving_destination_todo;
    const auto result = mesh.router.routeRepairRestarts("Fanouts routing", 8, false, &deferred, source_retries);
    require(!result.failed && result.attempted == 2 && result.completed == 2 &&
                deferred.empty() && mesh.router.repair_restart_todo.size() == 1 &&
                pnr::route_detail::sameRouteTask(mesh.router.repair_restart_todo.front(), second),
            "repeated preemption must keep the cut binding in the same stage");
    expectPath(mesh.route(first_trunk), first_path);
    expectPath(mesh.route(second_trunk), second_path);
    expectPath(mesh.route(first), first_branch);
    mesh.audit();
}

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
    checkCompetingRestarts();
}
// Check separate successful restarts and keep a branch caught in alternating cuts in its current stage.
// Called by runRoutingEngineRegression() for 5.7_repair_restarts_after_success.

} // namespace routing_engines
