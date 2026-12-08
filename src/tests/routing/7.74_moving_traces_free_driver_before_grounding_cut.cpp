#include "Mesh.h"

namespace routing_engines
{

namespace
{

void checkFreeDriverBeforeGrounding(bool free_route, bool nested_trunk = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord driver{0, 4}, branch{6, 4}, sibling{6, 3}, sink{8, 4};
    constexpr Coord landing{3, 5}, relay{6, 5};
    constexpr int occupied_dst = 70, free_dst = 71, alternate_arrival = 80;
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "completed_sink", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto seed = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, branch, sibling});

    const auto contested = mesh.jump(branch, sink, landing_node, occupied_dst, 2);
    mesh.arc(sink, CB_NODE_DST, occupied_dst, CB_NODE_LOCAL, input_local);
    const auto transit = occupyJump(mesh, contested);

    Route expected;
    if (free_route)
    {
        expected = {trunk.front(),
            mesh.jump(driver, landing, output_local, alternate_arrival, 3, true),
            mesh.jump(landing, relay, alternate_arrival, alternate_arrival, 3),
            mesh.jump(relay, sink, alternate_arrival, free_dst, 3)};
        mesh.ground(expected, sink, free_dst);
    }

    else
    {
        expected = {trunk[0], trunk[1], contested};
        mesh.ground(expected, sink, occupied_dst);
    }

    mesh.finalize();
    mesh.store(seed, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.moving_trunks_stage = nested_trunk;
    router.route_progress_stage = nested_trunk ? MOVING_TRUNKS_STAGE_INDEX : MOVING_DESTINATIONS_STAGE_INDEX;
    if (nested_trunk)
        router.moving_input_cells.insert(request.to);
    router.route_preemption_enabled = router.fanout_preemption_enabled = true;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, true);
    require(active.finish(traceMovingConnection(router, request, true,
                MovingForwardProbe::before_endpoint_relocation)),
            "the placed Fanout could not reach its input");
    require(router.route_stats.preempt_success == (free_route ? 0 : 1),
            "the free driver trace and the retained Grounding cut ran in the wrong order");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(seed), trunk);
    expectPath(mesh.route(transit.task), free_route ? transit.original : transit.bypass);
    mesh.audit();
}
// Compare a free driver path with an occupied retained Grounding and its provable replacement.
// Called by case774() in Moving Fanouts and nested Moving Trunks, with and without a free Takeoff.

} // namespace

void case774()
{
    checkFreeDriverBeforeGrounding(true);
    checkFreeDriverBeforeGrounding(false);
    checkFreeDriverBeforeGrounding(true, true);
    checkFreeDriverBeforeGrounding(false, true);
}
// Prefer a free driver path and preserve preemption when that path is absent.
// Called by runRoutingEngineRegression() for 7.74_moving_traces_free_driver_before_grounding_cut.

} // namespace routing_engines
