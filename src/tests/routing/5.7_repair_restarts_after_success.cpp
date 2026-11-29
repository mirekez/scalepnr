#include "Mesh.h"

#include <chrono>
#include <thread>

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
        pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX, "Moving destinations", 0, 60, 10);
    mesh.router.moving_stage = true;

    // Release each branch in a separate Repair call with its own completed requester.
    const auto exhaust = [&](Task &request, const Task &victim, size_t binding,
                             const Wire &hop, bool expire_repair = false)
    {
        mesh.cut(victim, binding, hop.from, hop.jump);
        mesh.tile(hop.from).cb_type->dst_src[hop.local].jump.clearBit(hop.jump);
        mesh.finalize();
        pnr::RouteDesign::BlockingRouteRepair repair(mesh.router, request, true);
        mesh.router.rememberCutRoute(*victim.net, binding);
        if (expire_repair)
        {
            require(pnr::RouteNetBudget::enterSearch(repair.net_budget),
                    "the completed requester needs a live budget before Repair");
            std::this_thread::sleep_for(std::chrono::milliseconds(1050));
        }
        require(repair.finish(true), "an exhausted Repair stopped its completed requester");
        require(!expire_repair || pnr::RouteNetBudget::timedOut(repair.net_budget),
                "the cut Repair did not observe the elapsed attempt budget");
        require(mesh.route(trunk).empty() && mesh.route(branch).empty() &&
                    mesh.router.repair_restart_todo.size() == 2,
                "Repair must queue both bindings for this cut");
        mesh.audit();
        mesh.arc(hop.from, CB_NODE_DST, hop.local, CB_NODE_SRC, hop.jump);
        mesh.finalize();
    };
    // Queue a cut tree after an exact failure or expiration during its blocking Repair.
    // Called by case57() before rebuilding either victim binding.

    const auto rebuild = [&](std::string_view stage)
    {
        std::vector<Task> moving_retries;
        const auto result =
            mesh.router.routeRepairRestarts(stage, 5, true, nullptr, moving_retries);
        require(!result.failed && result.completed == 2, "the restart did not rebuild both loads");
        expectPath(mesh.route(trunk), trunk_path);
        expectPath(mesh.route(branch), branch_path);
        mesh.audit();
    };

    exhaust(first_request, trunk, trunk_binding, trunk_path[3]);
    rebuild("Moving destinations");
    mesh.router.moving_stage = false;
    mesh.router.moving_trunks_stage = true;
    mesh.router.resetRouteProgressWatchdog(
        pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX, "Moving Trunks", 0, 60, 10);
    exhaust(second_request, branch, branch_binding, branch_path[3], true);
    rebuild("Moving Trunks");
    expectPath(mesh.route(first_request), first_path);
    expectPath(mesh.route(second_request), second_path);
}
// Allow a new cut of a completely rebuilt source tree to receive its own fresh attempt.
// Called by runRoutingEngineRegression() for 5.7_repair_restarts_after_success.

} // namespace routing_engines
