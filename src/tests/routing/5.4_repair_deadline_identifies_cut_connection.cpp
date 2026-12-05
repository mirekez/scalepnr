#include "Mesh.h"
#include "on_return.h"

#include <iostream>
#include <sstream>

namespace routing_engines
{

static void checkDeadlineCrossbars()
{
    Mesh mesh;
    constexpr Coord driver{2, 1}, takeoff{3, 1}, sink{7, 3}, grounding{6, 3};
    auto task = connection(mesh, driver, sink);
    mesh.tile(driver).cb_coord = takeoff;
    mesh.tile(sink).cb_coord = grounding;
    mesh.line({takeoff, grounding});
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_stage_deadline_enabled = true;
    router.route_deadline_diagnostics = true;
    router.route_stage_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    std::ostringstream output;
    {
        auto *previous = std::cout.rdbuf(output.rdbuf());
        on_return restore([&] { std::cout.rdbuf(previous); });
        pnr::route_detail::TaskCongestionDiagnostic active(router, task, "test deadline Crossbars");
    }

    const auto trace = output.str();
    require(trace.contains("reason=deadline_takeoff_crossbar tile=(3,1)") &&
            trace.contains("CANDIDATE_CB tile=(3,1)"),
            "the deadline trace omitted the driver's separate Takeoff Crossbar");
    require(trace.contains("reason=deadline_grounding_crossbar tile=(6,3)") &&
            trace.contains("CANDIDATE_CB tile=(6,3)"),
            "the deadline trace omitted the sink's separate Grounding Crossbar");
    router.route_stage_deadline = std::chrono::steady_clock::now() - std::chrono::seconds(1);
    require(router.routeStageSearchCancelled(), "the deadline did not expire between attempts");
    require(std::ranges::any_of(router.failure_decisions, [&](const auto &event)
    {
        return event.contains("END parent=0 operation=\"test deadline Crossbars\"") &&
               event.contains(task.net_name) && event.contains("process_cpu_ms=");
    }), "between-attempt deadline lost the completed task's CPU time");
}
// Require both endpoint snapshots and retain CPU attribution after the task returns.
// Called by case54() for an offset driver and sink in a numeric mesh.

void case54()
{
    checkDeadlineCrossbars();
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
// Check the active Repair attribution and both physical endpoint snapshots at a stage deadline.
// Called by runRoutingEngineRegression() for 5.4_repair_deadline_identifies_cut_connection.

} // namespace routing_engines
