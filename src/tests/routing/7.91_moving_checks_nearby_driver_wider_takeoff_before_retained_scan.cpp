#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case791()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(24, 22);
    constexpr Coord driver{10, 10}, sink{10, 12}, sibling_at{10, 9};
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &sibling = mesh.cell(sibling_at, "existing_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", sibling, "I0", "request");
    const auto retained = mesh.task(*request.net, *request.from, sibling);
    const auto trunk = mesh.line({driver, sibling_at});
    const auto expected = mesh.line({driver, {16, 10}, {17, 11}, {17, 17}, {11, 13}, sink});
    // Supply independent Grounding entries that can exhaust the component check.
    for (int relay = 0; relay < 4; ++relay)
    {
        const Coord remote{11 + relay % 2, 11 + relay / 2};
        const auto incoming = mesh.jump(remote, sink, 187, 90 + relay, 6, true);
        mesh.arc(sink, CB_NODE_DST, incoming.dst, CB_NODE_LOCAL, input_local);
        for (int joint = 240; joint < 800; ++joint)
            mesh.arc(remote, CB_NODE_JOINT, joint, CB_NODE_SRC, incoming.jump);
    }
    mesh.finalize();
    mesh.store(retained, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.route_preemption_enabled = false;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const auto wider_before = work(Engine::moving_trunk);
    const bool connected = traceMovingConnection(router, request, false,
                                                  MovingForwardProbe::before_endpoint_relocation);
    require(active.finish(connected), "the placed Fanout missed the nearby driver's free wider Takeoff");
    require(work(Engine::moving_trunk) - wider_before <= full_search_states_per_hop / 2,
            "the wider placed proof exceeded its reserved allowance");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_nearby_wider_arrivals") && event.contains("success=true");
    }), "the placed Fanout skipped the driver's nearby wider arrival proof");
    require(std::ranges::none_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_BEGIN phase=retained_tree");
    }), "the placed Fanout started the deep retained trace before checking the nearby driver");
    require(request.from->coord == driver && request.to->coord == sink && sibling.coord == sibling_at,
            "routing changed a placed endpoint");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(retained), trunk);
    mesh.audit();
}
// Connect a nearby Fanout through a free wider Takeoff before spending work on the retained tree.
// Called by runRoutingEngineRegression() for 7.91_moving_checks_nearby_driver_wider_takeoff_before_retained_scan.

} // namespace routing_engines
