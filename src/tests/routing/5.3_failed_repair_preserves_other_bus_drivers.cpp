#include "Mesh.h"
#include "RouteTaskTiming.h"

#include <stdexcept>
#include <string_view>

namespace routing_engines
{
namespace
{

// Exhaust Repair on one bus bit and check the stage's release or diagnostic policy.
// Called by case53() for a sibling, a logical alias, another pending Repair and Fanouts Moving.
void checkBusRelease(bool aliased_sibling, bool cut_independent, bool moving_fanouts = false)
{
    Mesh mesh;
    auto request = connection(mesh, {2, 1}, {5, 1});
    auto blocked = connection(mesh, {1, 3}, {7, 3});
    auto independent = connection(mesh, {1, 6}, {7, 6});
    auto &bus = *blocked.net;
    bus.designators.push_back(independent.net->designators.front());
    independent.net->designators.clear();
    independent.net = &bus;

    const Coord cut_tile{3, 3}, sibling_sink{6, 2};
    auto &load = mesh.cell(sibling_sink, "sibling", {{"I0", false}});
    mesh.net(*blocked.from, "O", load, "I0", "bus");
    auto branch = mesh.task(bus, *blocked.from, load);
    if (aliased_sibling)
    {
        auto &alias = mesh.module->nets.emplace_back();
        alias.name = "bus_bit_alias";
        branch.net = &alias;
    }

    const auto closed_path = mesh.line({{1, 3}, {2, 3}, cut_tile, {5, 3}, {7, 3}});
    const auto branch_path = mesh.line({{1, 3}, {2, 2}, sibling_sink});
    const Coord independent_cut{3, 6};
    const auto independent_path = mesh.line({{1, 6}, {2, 6}, independent_cut, {5, 6}, {7, 6}});
    const auto request_path = mesh.line({{2, 1}, {5, 1}});
    const auto binding = mesh.store(blocked, closed_path);
    mesh.store(branch, branch_path);
    const auto independent_binding = mesh.store(independent, independent_path);
    mesh.store(request, request_path);
    mesh.cut(blocked, binding, cut_tile, closed_path[3].jump);
    mesh.tile(cut_tile).cb_type->dst_src[landing_node].nodes.clearBit(closed_path[3].jump);
    if (cut_independent)
        mesh.cut(independent, independent_binding, independent_cut, independent_path[3].jump);
    mesh.finalize();

    pnr::RouteDesign::BlockingRouteRepair repair(mesh.router, request, true);
    mesh.router.rememberCutRoute(bus, binding);
    if (cut_independent)
        mesh.router.rememberCutRoute(bus, independent_binding);
    if (moving_fanouts)
    {
        mesh.router.moving_stage = true;
        mesh.router.preserve_routes = true;
        mesh.router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
        bool failed = false;
        try
        {
            repair.finish(true);
        }
        catch (const std::runtime_error &error)
        {
            failed = std::string_view(error.what()) ==
                "routing failed: Moving destinations: GAP repair failed";
        }
        require(failed && mesh.router.route_stage_failed,
                "Fanouts Moving must report the failed GAP as a hard failure");
        require(mesh.router.repair_restart_todo.empty() && fpga::hasRouteGaps(mesh.route(blocked)),
                "Fanouts Moving released or requeued the binding being diagnosed");
        expectPath(mesh.route(branch), branch_path);
    }
    else
    {
        require(repair.finish(true), "exhausted Repair interrupted its completed requester");
        require(mesh.route(blocked).empty() && mesh.route(branch).empty(),
                "the released source still owns a trunk or sibling route");
        const auto &queue = mesh.router.repair_restart_todo;
        require(queue.size() == 2 && pnr::route_detail::sameRouteTask(queue[0], blocked) &&
                    !queue[0].fanout && pnr::route_detail::sameRouteTask(queue[1], branch) &&
                    queue[1].fanout,
                "Repair did not queue just the affected trunk and its Fanout");
    }
    require(mesh.router.routeTaskIsComplete(independent),
            "exhausted Repair released an independent driver on the same bus");
    expectPath(mesh.route(independent), independent_path);
    expectPath(mesh.route(request), request_path);
    mesh.audit();
}

} // namespace

// Preserve unrelated bus bits during the handoff from Repair to ordinary routing.
// Called by runRoutingEngineRegression() for 5.3_failed_repair_preserves_other_bus_drivers.
void case53()
{
    checkBusRelease(false, false);
    checkBusRelease(true, false);
    checkBusRelease(false, true);
    checkBusRelease(false, false, true);
}

} // namespace routing_engines
