#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

static void checkRemoteFanoutTakeoff(bool held_trunk_input)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(30, 47);
    constexpr Coord driver{16, 2}, sink{16, 40};
    const Coord sibling_at = held_trunk_input ? Coord{18, 23} : Coord{18, 37};
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &sibling = mesh.cell(sibling_at, "existing_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", sibling, "I0", "request");
    const auto retained = mesh.task(*request.net, *request.from, sibling);
    const auto trunk = held_trunk_input ? mesh.line({driver, {20, 7}, {20, 12}, {20, 18}, sibling_at})
        : mesh.line({driver, {20, 7}, {20, 12}, {20, 18}, {20, 24},
                                  {20, 30}, {17, 35}, {17, 36}, sibling_at});
    const auto expected = mesh.line({driver, {16, 4}, {16, 6}, {12, 10}, {9, 14}, {9, 18},
                                     {9, 22}, {9, 26}, {9, 30}, {9, 34}, {9, 38}, sink});

    for (int lane = 0; lane < 4; ++lane)
    {
        const Coord decoy{sink.x + 1 + lane % 2, sink.y - 2 - lane / 2};
        const auto entry = mesh.jump(decoy, sink, 187, 12 + lane, 6, true);
        mesh.arc(sink, CB_NODE_DST, entry.dst, CB_NODE_LOCAL, input_local);
        for (int joint = 240; joint < 800; ++joint)
            mesh.arc(decoy, CB_NODE_JOINT, joint, CB_NODE_SRC, entry.jump);
    }
    mesh.finalize();
    mesh.store(retained, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.moving_trunks_stage = held_trunk_input;
    router.route_progress_stage = held_trunk_input ? MOVING_TRUNKS_STAGE_INDEX : MOVING_DESTINATIONS_STAGE_INDEX;
    if (held_trunk_input)
        router.moving_input_cells.insert(request.to);
    router.route_preemption_enabled = false;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const auto wider_before = work(Engine::moving_trunk);
    const bool connected = traceMovingConnection(router, request, false,
                                                  MovingForwardProbe::before_endpoint_relocation);
    require(active.finish(connected), "the placed remote Fanout missed the free Takeoff");
    const auto phase = held_trunk_input ? "phase=source_held_arrivals" : "phase=source_remote_fanout_arrivals";
    require(std::ranges::any_of(router.failure_decisions, [phase](const auto &event)
    {
        return event.contains(phase) && event.contains("success=true");
    }), "the placed Fanout skipped the driver work reserved for the free remote path");
    require(std::ranges::none_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_BEGIN phase=retained_tree");
    }), "the placed Fanout traced the retained tree deeply before checking the wider Takeoff");
    require(work(Engine::moving_trunk) - wider_before <= 2 * full_search_states_per_hop,
            "the remote Takeoff exceeded the placed driver's Grounding allowance");
    require(request.from->coord == driver && request.to->coord == sink && router.route_stats.preempt_success == 0,
            "the free remote Takeoff moved an endpoint or displaced an owner");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(retained), trunk);
    mesh.audit();
}
// Verify that a remote Fanout finds its wider free Takeoff before the deep retained trace.
// Called by case7100() for a placed Fanout and an unbound input of a held trunk sink.

void case7100()
{
    checkRemoteFanoutTakeoff(false);
    checkRemoteFanoutTakeoff(true);
}
// Check remote fanout Takeoff priority during both Moving stages.
// Called by runRoutingEngineRegression() for 7.100_moving_checks_remote_fanout_takeoff_before_retained_trace.

} // namespace routing_engines
