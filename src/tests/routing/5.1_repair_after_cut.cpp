#include "Mesh.h"

namespace routing_engines
{

// Drain a second cut after the first net exhausts all Repair paths.
// Used by case51() for both soft and hard requester stages.
static void finishIndependentCuts(bool hard_failure)
{
    Mesh mesh;
    auto request = connection(mesh, {2, 1}, {5, 1});
    auto blocked = connection(mesh, {1, 3}, {7, 3});
    auto open = connection(mesh, {1, 5}, {7, 5});
    const auto closed_path = mesh.line({{1, 3}, {2, 3}, {3, 3}, {5, 3}, {7, 3}});
    const auto open_path = mesh.line({{1, 5}, {2, 5}, {3, 5}, {5, 5}, {7, 5}});
    const auto closed_id = mesh.store(blocked, closed_path);
    const auto open_id = mesh.store(open, open_path);
    mesh.store(request, mesh.line({{2, 1}, {5, 1}}));
    mesh.cut(blocked, closed_id, {3, 3}, closed_path[3].jump);
    mesh.cut(open, open_id, {3, 5}, open_path[3].jump);
    mesh.tile({3, 3}).cb_type->dst_src[landing_node].jump.clearBit(closed_path[3].jump);
    mesh.finalize();
    pnr::RouteDesign::BlockingRouteRepair repair(mesh.router, request, hard_failure);
    mesh.router.rememberCutRoute(*blocked.net, closed_id);
    mesh.router.rememberCutRoute(*open.net, open_id);
    require(repair.finish(true) && !mesh.router.route_stage_failed && mesh.router.routeTaskIsComplete(request),
            "one failed victim stopped the requesting connection");
    const auto &queue = mesh.router.pending_route_todo;
    require(mesh.route(blocked).empty() && queue.size() == 1 && queue.front().net == blocked.net,
            "only the disconnected net should return as an ordinary task");
    expectPath(mesh.route(open), open_path);
    mesh.audit();
}

// Complete the already-cut owner's GAP before the requester returns.
// Used by 5.1_repair_after_cut.
void case51()
{
    finishIndependentCuts(false);
    finishIndependentCuts(true);
    Mesh m;
    auto requester = connection(m, {3, 3}, {7, 3});
    const auto proposed = m.line({{3, 3}, {4, 3}, {7, 3}});
    const auto owner = occupyJump(m, proposed[1]);
    m.finalize();
    m.router.route_preemption_enabled = true;
    pnr::RouteDesign::BlockingRouteRepair repair(m.router, requester, true);
    require(pnr::RouteDesign::preemptTakeoff(&m.router, proposed[1], requester, true),
            "cannot cut the registered transit owner");
    require(fpga::hasRouteGaps(m.route(owner.task)), "cut did not preserve a route GAP");
    m.store(requester, proposed);
    require(repair.finish(true), "blocking repair did not finish the cut binding");
    expectPath(m.route(requester), proposed);
    expectPath(m.route(owner.task), owner.bypass);
    require(m.router.pending_route_todo.empty(), "repair deferred the cut binding");
    m.audit();
}

} // namespace routing_engines
