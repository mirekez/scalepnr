#include "Mesh.h"

namespace routing_engines
{

// Check the physical victim and its requester are both identified when a GAP repair is cancelled.
// Called by runRoutingEngineRegression() for 5.4_repair_deadline_identifies_cut_connection.
void case54()
{
    Mesh mesh;
    auto request = connection(mesh, {2, 1}, {5, 1});
    request.net_name = "requesting_connection";
    auto victim = connection(mesh, {1, 3}, {7, 3});
    victim.net_name = "cut_connection";
    const auto path = mesh.line({{1, 3}, {2, 3}, {3, 3}, {5, 3}, {7, 3}});
    const auto binding = mesh.store(victim, path);
    const auto request_path = mesh.line({{2, 1}, {5, 1}});
    mesh.store(request, request_path);
    mesh.cut(victim, binding, {3, 3}, path[3].jump);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    pnr::route_detail::TaskCongestionDiagnostic enclosing(router, request, "test requesting move");
    router.route_stage_deadline_enabled = true;
    router.route_stage_deadline = std::chrono::steady_clock::now() - std::chrono::seconds(1);
    require(!router.repairCutRoute(victim, binding, true) && router.route_stage_deadline_expired,
            "the expired stage did work on the cut connection");
    const auto reports = [&](const Task &task, std::string_view operation)
    {
        return std::ranges::any_of(router.failure_decisions, [&](const std::string &line)
        {
            return line.contains("DEADLINE_TASK") && line.contains(operation) &&
                   line.contains(task.net_name) && line.contains("process_cpu_ms=");
        });
    };
    require(reports(request, "test requesting move"), "deadline lost the requesting connection");
    require(reports(victim, "repairCutRoute"), "deadline attributed the GAP repair to the requester alone");
    require(fpga::hasRouteGaps(mesh.route(victim)) && router.repair_restart_todo.empty(),
            "cancelled Repair released the victim instead of retaining its GAP");
    expectPath(mesh.route(request), request_path);
    mesh.audit();
}

} // namespace routing_engines
