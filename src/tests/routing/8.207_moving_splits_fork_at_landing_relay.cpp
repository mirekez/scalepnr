#include "Mesh.h"
#include "MovedSourceTrunks.h"
#include "TraceRouteForward.h"

namespace routing_engines
{
static void checkRelaySplit(bool compact)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord old{1, 4}, local{4, 4}, remote{6, 4}, pending{9, 4}, placed{6, 2};
    auto &driver = mesh.cell(old, "driver", {{"O", true}});
    auto &first = mesh.cell(local, "first", {{"I0", false}});
    auto &second = mesh.cell(pending, "second", {{"I0", false}}, true);
    auto &net = mesh.net(driver, "O", first, "I0", "shared");
    mesh.net(driver, "O", second, "I0", "shared");
    auto owner = mesh.task(net, driver, first);
    auto follower = mesh.task(net, driver, second);
    follower.fanout = true;
    mesh.packable(remote);
    Route path{mesh.pin(old, output_local, true), mesh.jump(old, local, output_local, anchor_node, 0, true)};
    if (compact)
        mesh.ground(path, local, anchor_node, input_local, anchor_node);
    else
    {
        mesh.arc(local, CB_NODE_DST, anchor_node, CB_NODE_JOINT, anchor_node);
        mesh.arc(local, CB_NODE_JOINT, anchor_node, CB_NODE_LOCAL, input_local);
        pnr::appendRouteEdge(path, local, CB_NODE_DST, anchor_node, local, CB_NODE_JOINT, anchor_node);
        pnr::appendRouteEdge(path, local, CB_NODE_JOINT, anchor_node, local, CB_NODE_LOCAL, input_local);
        path.push_back(mesh.pin(local, input_local, false));
    }
    const auto exit = mesh.jump(local, remote, 71);
    mesh.arc(local, CB_NODE_JOINT, anchor_node, CB_NODE_SRC, exit.jump);
    mesh.arc(remote, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, input_local);
    mesh.jump(placed, remote, output_local, anchor_node, 0, true);
    mesh.jump(placed, local, output_local, 44, 0, true);
    mesh.arc(local, CB_NODE_DST, 44, CB_NODE_LOCAL, input_local);
    mesh.finalize();
    const auto original = mesh.store(owner, path);
    mesh.router.moving_stage = true;
    std::string reason;
    require(mesh.router.moveSinkAndReconnect(follower, nullptr, &follower, &reason), reason);
    const auto &branch = mesh.route(follower);
    require(second.coord == remote && branch.front().type == Wire::WIRE_FORK &&
            branch.front().to_node_type == CB_NODE_JOINT, "expected the branch to leave the Landing JOINT");
    mesh.audit();
    driver.coord = placed;
    driver.tile.set(static_cast<Referable<Tile> *>(&mesh.tile(placed)));
    pnr::MovedSourceTrunks plan;
    require(plan.planReconnections(mesh.router, {&net}, {&driver}, true),
            "the JOINT branch can keep its next arrival while the local input changes Landing");
    require(plan.retained.size() == 1 && !plan.retained.contains({&net, original}),
            "only the downstream branch should retain its Landing");
    require(mesh.route(owner).front().from == old && mesh.route(follower).front().type == Wire::WIRE_FORK,
            "planning changed a live branch before installation");
    plan.install();
    require(mesh.route(follower).front().from == placed && mesh.router.routeTaskIsComplete(follower),
            "the retained branch did not reconnect to the relocated driver");
    require(discardNetBranch(net, original), "failed to release the displaced input");
    owner.fanout = true;
    require(mesh.router.routeFanoutTask(owner) && mesh.router.routeTaskIsComplete(owner) &&
            mesh.router.routeTaskIsComplete(follower), "failed to finish both loads after splitting the fork");
    const auto &state = mesh.tile(local).cb;
    require(state.dst_busy.nodes.testBit(44) && !state.dst_busy.nodes.testBit(anchor_node) &&
            !state.joint_busy.nodes.testBit(anchor_node) && !state.src_busy.nodes.testBit(exit.jump),
            "the old fork is still leased or the new Landing is missing");
    mesh.audit();
}
// Retain the remote JUMP and reroute the local load after losing its arrival and relay.
// Called by case8207() for compact and typed Landings.

void case8207()
{
    checkRelaySplit(true);
    checkRelaySplit(false);
}
// Exercise both relay encodings with a fork built by sink Moving.
// Called by runRoutingEngineRegression() for 8.207_moving_splits_fork_at_landing_relay.
} // namespace routing_engines
