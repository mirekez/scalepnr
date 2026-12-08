#include "Mesh.h"

#include <array>

namespace routing_engines
{

void case771()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(26, 16);
    constexpr Coord driver{8, 7}, remote{4, 7}, near{16, 9}, sibling{20, 8}, sink{22, 9};
    constexpr int dead_arrival = 16, good_arrival = 74, direct_arrival = 75;
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "completed_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, remote, {10, 7}, near, sibling});
    Route expected{trunk[0], trunk[1], trunk[2], trunk[3],
                   mesh.jump(near, {17, 10}, landing_node), mesh.jump({17, 10}, {20, 10}, landing_node),
                   mesh.jump({20, 10}, sink, landing_node, good_arrival)};
    mesh.ground(expected, sink, good_arrival);
    mesh.jump(driver, {15, 8}, output_local, direct_arrival, 1, true);
    mesh.jump({15, 8}, sink, direct_arrival, direct_arrival);
    mesh.arc(sink, CB_NODE_DST, direct_arrival, CB_NODE_LOCAL, input_local);

    constexpr std::array dead_corridor{Coord{14, 6}, Coord{15, 6}, Coord{16, 6}, Coord{17, 6},
        Coord{18, 6}, Coord{19, 6}, Coord{20, 7}, Coord{21, 8}};
    constexpr int lanes = 8, lane_dst = 80;
    for (size_t index = 1; index < dead_corridor.size(); ++index)
        for (int from = 0; from < lanes; ++from)
            for (int to = 0; to < lanes; ++to)
                mesh.jump(dead_corridor[index - 1], dead_corridor[index], lane_dst + from, lane_dst + to, to);
    for (int lane = 0; lane < lanes; ++lane)
        mesh.jump(dead_corridor.back(), sink, lane_dst + lane, dead_arrival);
    for (int joint = 240; joint < 1240; ++joint)
    {
        mesh.arc(sink, CB_NODE_DST, dead_arrival, CB_NODE_JOINT, joint);
        mesh.arc(sink, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);
    }
    mesh.finalize();
    mesh.store(trunk_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    require(traceMovingConnection(router, request, true, MovingForwardProbe::before_endpoint_relocation),
            "the remote retained probe left no usable route at the placed sink");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(trunk_task), trunk);
    require(router.route_stats.preempt_success == 0, "the nearby retained proof displaced a branch");
    mesh.audit();
}
// Keep Forward Grounding work when a remote retained probe exhausts its allowance.
// Called by runRoutingEngineRegression() for 7.71_moving_reserves_work_after_remote_retained_grounding.
// Each lane and JOINT supplies a distinct physical arc in the disconnected corridor.

} // namespace routing_engines
