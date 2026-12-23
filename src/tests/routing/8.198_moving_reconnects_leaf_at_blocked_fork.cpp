#include "Mesh.h"
#include "RouteFork.h"

namespace routing_engines
{
namespace
{
void checkForkLanding(bool leaf_owns_fork, bool alternate_landing)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(12, 10);
    constexpr Coord input{1, 3}, placed{4, 3}, old{8, 3}, fork{8, 5}, next{6, 5}, far{6, 7};
    constexpr int alternate = 72;
    auto &source = mesh.cell(input, "trigger", {{"O", true}});
    auto &moving = mesh.cell(old, "moving", {{"I0", false}, {"O", true}}, true);
    auto &leaf = mesh.cell(fork, "local_leaf", {{"I0", false}});
    auto &load = mesh.cell(far, "far_leaf", {{"I0", false}});
    source.outline.fixed = leaf.outline.fixed = load.outline.fixed = true;
    mesh.packable(placed);
    auto trigger = mesh.task(mesh.net(source, "O", moving, "I0", "input"), source, moving);
    auto &net = mesh.net(moving, "O", leaf, "I0", "shared");
    mesh.net(moving, "O", load, "I0", "shared");
    auto local = mesh.task(net, moving, leaf);
    auto distant = mesh.task(net, moving, load);
    const auto arrival = mesh.line({input, placed});
    const auto original = leaf_owns_fork ? mesh.line({old, fork}) : mesh.line({old, fork, next, far});
    Route branch;
    if (leaf_owns_fork)
        branch = {mesh.jump(fork, next, anchor_node), mesh.jump(next, far, anchor_node)};
    mesh.ground(branch, leaf_owns_fork ? far : fork, anchor_node);
    branch.front().pos = ROUTE_POS_FORK;
    branch.front().owns_dst = false;
    const auto survivor = mesh.line({placed, next, far});
    if (alternate_landing)
    {
        mesh.jump(next, fork, anchor_node, alternate);
        mesh.arc(fork, CB_NODE_DST, alternate, CB_NODE_LOCAL, input_local);
    }
    mesh.finalize();
    mesh.store(leaf_owns_fork ? local : distant, original);
    const auto &child = leaf_owns_fork ? distant : local;
    mesh.store(child, branch);
    auto &stored = child.to->wires.front();
    stored.insert(stored.begin(), routeFork(fork, CB_NODE_DST, anchor_node));
    mesh.audit();

    auto &router = mesh.router;
    router.moving_stage = true;
    std::string reason;
    const bool connected = router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(connected == alternate_landing, "unexpected fork reconnection result: " + reason);
    require(router.routeTaskIsComplete(local) && router.routeTaskIsComplete(distant),
            "the fork lost a sink");
    if (connected)
    {
        require(moving.coord == placed && router.routeTaskIsComplete(trigger), "trigger not installed");
        expectPath(mesh.route(trigger), arrival);
        expectPath(mesh.route(distant), survivor);
        require(mesh.tile(fork).cb.dst_busy.nodes.testBit(alternate) &&
                !mesh.tile(fork).cb.dst_busy.nodes.testBit(anchor_node),
                "the local leaf must change Landing and release its old DST");
    }
    else
    {
        require(moving.coord == old && !router.routeTaskIsComplete(trigger), "failed move did not roll back");
        expectPath(mesh.route(leaf_owns_fork ? local : distant), original);
        require(mesh.tile(fork).cb.dst_busy.nodes.testBit(anchor_node), "rollback released the fork");
    }
    mesh.audit();
}
// Exercise a blocked fork with a local load and a longer branch that can keep its suffix.
// Called by case8198() for both ownership orders and a failed relocation.

} // namespace

void case8198()
{
    checkForkLanding(true, true);
    checkForkLanding(false, true);
    checkForkLanding(false, false);
}
// Verify the output plan treats both owners of the common JUMP consistently.
// Called by runRoutingEngineRegression() for 8.198_moving_reconnects_leaf_at_blocked_fork.
} // namespace routing_engines
