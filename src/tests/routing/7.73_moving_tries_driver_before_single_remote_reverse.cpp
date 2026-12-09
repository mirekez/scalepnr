#include "Mesh.h"

#include <algorithm>
#include <array>

namespace routing_engines
{

static void checkPlacedDriverToOccupiedGrounding()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord driver{8, 4}, sibling{8, 5}, approach{3, 4}, sink{1, 4}, owner_driver{1, 3};
    constexpr int arrival = 40, shared_joint = 63;
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    request.to->outline.fixed = request.from->outline.fixed = true;
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto sibling_task = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, sibling});
    Route expected{mesh.pin(driver, output_local, true),
                   mesh.jump(driver, approach, output_local, landing_node, 0, true),
                   mesh.jump(approach, sink, landing_node, arrival)};
    mesh.ground(expected, sink, arrival, input_local, shared_joint);

    auto &owner_from = mesh.cell(owner_driver, "grounding_owner", {{"O", true}});
    auto &owner_to = mesh.cell(sink, "grounding_sink", {{"I1", false}});
    auto &owner_net = mesh.net(owner_from, "O", owner_to, "I1", "occupied_grounding");
    const auto owner = mesh.task(owner_net, owner_from, owner_to, "I1");
    Route original{mesh.pin(owner_driver, output_local, true),
                   mesh.jump(owner_driver, sink, output_local, 71, 0, true)};
    mesh.ground(original, sink, 71, secondary_local, shared_joint);
    Route bypass{original.front(), mesh.jump(owner_driver, sink, output_local, 72, 1, true)};
    mesh.ground(bypass, sink, 72, secondary_local);
    mesh.finalize();
    mesh.store(owner, original);
    mesh.store(sibling_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.moving_input_cells.insert(request.to);
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const bool routed = traceMovingConnection(router, request, true, MovingForwardProbe::before_endpoint_relocation);
    require(active.finish(routed), "the held Fanout missed the occupied Grounding from its placed driver");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(sibling_task), trunk);
    expectPath(mesh.route(owner), bypass);
    require(router.pending_route_todo.empty() && router.route_stats.preempt_success == 1,
            "the placed proof did not finish its single replacement in the active call");
    mesh.audit();
}
// Verify that the placed driver can reach occupied Grounding while preserving its separate sibling route.
// Called by case773().

static void checkRemoteBranches(bool two_branches)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(32, 16);
    constexpr Coord driver{3, 8}, sibling{7, 8}, sink{25, 8};
    constexpr int dead_arrival = 16;
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto stable = mesh.task(*request.net, *request.from, other);
    const auto trunk = two_branches ? mesh.line({driver, {5, 8}, sibling})
                                    : mesh.line({driver, sibling});
    const auto expected = mesh.line({driver, {9, 9}, {15, 9}, {21, 9}, sink});

    constexpr std::array dead_corridor{Coord{14, 6}, Coord{15, 6}, Coord{16, 6}, Coord{17, 6},
        Coord{18, 6}, Coord{19, 6}, Coord{20, 6}, Coord{21, 6}, Coord{22, 6},
        Coord{23, 6}, Coord{24, 7}};
    constexpr int lane_dst = 80, lanes = 8;
    for (size_t index = 1; index < dead_corridor.size(); ++index)
        for (int from = 0; from < lanes; ++from)
            for (int to = 0; to < lanes; ++to)
                mesh.jump(dead_corridor[index - 1], dead_corridor[index], lane_dst + from, lane_dst + to, to);
    for (int lane = 0; lane < lanes; ++lane)
        mesh.jump(dead_corridor.back(), sink, lane_dst + lane, dead_arrival);
    for (int joint = 240; joint < 2640; ++joint)
    {
        mesh.arc(sink, CB_NODE_DST, dead_arrival, CB_NODE_JOINT, joint);
        mesh.arc(sink, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);
    }
    mesh.finalize();
    mesh.store(stable, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    require(traceMovingConnection(router, request, true, MovingForwardProbe::before_endpoint_relocation),
            "the independent free Takeoff did not complete the placed connection");
    require(std::ranges::none_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=remote_retained_grounding");
    }), "Moving spent the reverse search allowance on remote branches before trying the driver's route");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(stable), trunk);
    mesh.audit();
}
// Route a placed Fanout from the driver before deeply searching backward toward distant branches.
// Called by case773() with one retained arrival and again with two.

void case773()
{
    checkRemoteBranches(false);
    checkRemoteBranches(true);
    checkPlacedDriverToOccupiedGrounding();
}
// Check the placed driver's priority across remote free and occupied Grounding choices.
// Called by runRoutingEngineRegression() for 7.73_moving_tries_driver_before_single_remote_reverse.

} // namespace routing_engines
