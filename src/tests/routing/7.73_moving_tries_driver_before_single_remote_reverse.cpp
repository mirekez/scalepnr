#include "Mesh.h"

#include <algorithm>
#include <array>

namespace routing_engines
{

void case773()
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
    const auto trunk = mesh.line({driver, sibling});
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
    }), "Moving spent the reverse search allowance on a single remote branch before trying the driver's route");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(stable), trunk);
    mesh.audit();
}
// Route a placed Fanout from the driver before deeply searching backward toward one remote branch.
// Called by runRoutingEngineRegression() for 7.73_moving_tries_driver_before_single_remote_reverse.
// The loops build distinct predecessor lanes and Grounding arcs that are unrelated to the retained branch.

} // namespace routing_engines
