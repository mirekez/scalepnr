#include "Mesh.h"

#include <algorithm>
#include <array>

namespace routing_engines
{

void case798()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord driver{7, 9}, sink{8, 1}, sibling_at{9, 8};
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &sibling = mesh.cell(sibling_at, "existing_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", sibling, "I0", "request");
    const auto retained = mesh.task(*request.net, *request.from, sibling);
    const auto trunk = mesh.line({driver, {9, 7}, sibling_at});
    const auto expected = mesh.line({driver, {0, 9}, {1, 6}, {1, 3}, {1, 1}, sink});

    for (int branch = 0; branch < 4; ++branch)
    {
        const Coord remote{6 + branch % 2, 2 + branch / 2};
        const auto incoming = mesh.jump(remote, sink, 187, 24 + branch, 6, true);
        mesh.arc(sink, CB_NODE_DST, incoming.dst, CB_NODE_LOCAL, input_local);
        for (int joint = 240; joint < 840; ++joint)
            mesh.arc(remote, CB_NODE_JOINT, joint, CB_NODE_SRC, incoming.jump);
    }

    constexpr std::array side_branch{Coord{9, 7}, Coord{8, 8}, Coord{6, 8},
                                     Coord{5, 9}, Coord{4, 8}, Coord{3, 9}};
    constexpr int branch_dst = 64, lanes = 5;
    for (size_t step = 1; step < side_branch.size(); ++step)
        for (int lane = 0; lane < lanes; ++lane)
        {
            const Coord from = side_branch[step - 1];
            const auto edge = mesh.jump(from, side_branch[step],
                                        step == 1 ? landing_node : branch_dst,
                                        branch_dst + lane, lane);
            if (step > 1)
                for (int arrival = 1; arrival < lanes; ++arrival)
                    mesh.arc(from, CB_NODE_DST, branch_dst + arrival, CB_NODE_SRC, edge.jump);
        }
    mesh.finalize();
    mesh.store(retained, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const auto before = work(Engine::moving_destination);
    const bool connected = traceMovingConnection(router, request, false,
                                                 MovingForwardProbe::before_endpoint_relocation);
    require(connected && active.finish(connected), "the placed Fanout missed the remote driver's free wider Takeoff");
    require(work(Engine::moving_destination) - before <= 25,
            "the placed attempt spent Forward work on a side branch without a Grounding");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_backward") &&
               event.contains("wide_takeoff=true") && event.contains("success=true");
    }), "the placed Fanout skipped the reserved Takeoff proof");
    require(std::ranges::none_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_BEGIN phase=retained_tree");
    }), "the placed Fanout searched the deep retained tree before the remote wider Takeoff");
    require(request.from->coord == driver && request.to->coord == sink && sibling.coord == sibling_at,
            "routing changed a placed endpoint");
    require(router.route_stats.preempt_success == 0, "the free Takeoff displaced an owner");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(retained), trunk);
    mesh.audit();
}
// Complete a placed Fanout through a remote wider Takeoff before the deep retained trace.
// Called by runRoutingEngineRegression() for 7.98_moving_checks_remote_driver_before_retained_scan.

} // namespace routing_engines
