#include "Mesh.h"

namespace routing_engines
{
static void preemptDeepJoint()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord original{1, 2}, driver{1, 4}, sink{8, 4};
    constexpr Coord incumbent{7, 6}, bypass{8, 6};
    constexpr int dst = 41, owner_dst = 43, bypass_dst = 44, contested = 61;
    auto &source = mesh.cell(original, "moving_driver", {{"O", true}}, true);
    auto &load = mesh.cell(sink, "held_input", {{"I0", false}});
    mesh.packable(driver);
    auto &net = mesh.net(source, "O", load, "I0", "deep_landing");
    auto task = mesh.task(net, source, load);
    mesh.jump(driver, sink, output_local, dst, 0, true);
    mesh.arc(sink, CB_NODE_DST, dst, CB_NODE_JOINT, contested);
    mesh.arc(sink, CB_NODE_JOINT, contested, CB_NODE_JOINT, 62);
    mesh.arc(sink, CB_NODE_JOINT, 62, CB_NODE_JOINT, 63);
    mesh.arc(sink, CB_NODE_JOINT, 63, CB_NODE_LOCAL, input_local);

    auto &other = mesh.cell(incumbent, "other_driver", {{"O", true}});
    auto &neighbor = mesh.cell(sink, "other_input", {{"I1", false}});
    auto &other_net = mesh.net(other, "O", neighbor, "I1", "existing_landing");
    auto owner = mesh.task(other_net, other, neighbor, "I1");
    Route previous{mesh.pin(incumbent, output_local, true),
                   mesh.jump(incumbent, sink, output_local, owner_dst, 0, true)};
    mesh.ground(previous, sink, owner_dst, secondary_local, contested);
    Route replacement{previous.front(), mesh.jump(incumbent, bypass, output_local, bypass_dst, 0, true),
                      mesh.jump(bypass, sink, bypass_dst, bypass_dst)};
    mesh.ground(replacement, sink, bypass_dst, secondary_local);
    mesh.finalize();
    mesh.store(owner, previous);

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    pnr::RouteDesign::MovingConnectionFailure parent;
    std::string reason;
    const bool complete = router.routeWithDriverMoving(task, nullptr, &reason, nullptr, nullptr, nullptr, &parent);
    require(complete, "failed to preempt the third JOINT from the pin: " + reason);
    require(source.coord == driver && load.coord == sink && router.routeTaskIsComplete(task) &&
            router.routeTaskIsComplete(owner), "Moving left an incomplete connection");
    const auto &route = mesh.route(task);
    require(route.size() == 7 && route[2].from_node == dst && route[2].to_node == contested &&
            route[3].to_node == 62 && route[4].to_node == 63 && route[5].to_node == input_local,
            "the installed route must contain the entire Landing");
    expectPath(mesh.route(owner), replacement);
    mesh.audit();
}
// Check occupied Landing discovery, replacement and installation through three JOINTs.
// Called by case8184() for a contested intermediate node.

static void preemptDeepArrival()
{
    using namespace fpga;
    Mesh mesh;
    const Coord old{0, 4}, driver{8, 3}, relay{0, 3}, fork{1, 3}, sink{2, 2};
    auto task = connection(mesh, old, sink);
    mesh.packable(driver);
    mesh.jump(driver, relay, output_local, anchor_node, 0, true);
    mesh.jump(relay, fork, anchor_node);
    auto jump = mesh.jump(fork, sink, anchor_node);
    const auto owner = occupyJump(mesh, jump);
    mesh.arc(sink, CB_NODE_DST, anchor_node, CB_NODE_JOINT, 24);
    mesh.arc(sink, CB_NODE_JOINT, 24, CB_NODE_JOINT, 10);
    mesh.arc(sink, CB_NODE_JOINT, 10, CB_NODE_LOCAL, 78);
    mesh.arc(sink, CB_NODE_LOCAL, 78, CB_NODE_JOINT, 29);
    mesh.arc(sink, CB_NODE_JOINT, 29, CB_NODE_JOINT, 10);
    mesh.arc(sink, CB_NODE_JOINT, 29, CB_NODE_LOCAL, input_local);
    mesh.finalize();
    mesh.router.route_preemption_enabled = true;
    std::string reason;
    const bool complete = mesh.router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(complete, "failed to replace the incoming JUMP: " + reason);
    const auto &route = mesh.route(task);
    require(task.from->coord == driver && mesh.router.routeTaskIsComplete(task) &&
            route.size() == 10 && route[4].from_node == anchor_node &&
            route[4].to_node == 24 && route[5].to_node == 10 &&
            route[6].to_node_type == CB_NODE_LOCAL && route[6].to_node == 78 &&
            route[7].to_node == 29 && route[8].to_node == input_local,
            "the installed route must preserve the mixed path without a cycle");
    expectPath(mesh.route(owner.task), owner.bypass);
    mesh.audit();
}
// Check that a busy incoming JUMP can be replaced beyond a mixed LOCAL and JOINT chain.
// Called by case8184() for a contested DST.

void case8184()
{
    preemptDeepJoint();
    preemptDeepArrival();
}
// Exercise both kinds of contention beyond the compact Landing representation.
// Called by runRoutingEngineRegression() for 8.184_moving_preempts_deep_landing.
} // namespace routing_engines
