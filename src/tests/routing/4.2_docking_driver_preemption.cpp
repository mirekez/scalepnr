#include "Mesh.h"

#include <optional>

namespace routing_engines
{
namespace
{

enum class TakeoffBlocker
{
    src,
    joint,
    protected_src,
    disconnected,
    no_repair,
};

// Give a real transit route the first JOINT, with a separate physical jump and bypass.
// Used by checkDriverPreemption() to isolate JOINT occupancy from SRC and DST occupancy.
Transit occupyTakeoffJoint(Mesh &mesh, Coord takeoff, int joint)
{
    const Coord source{0, 0}, departure{1, 0}, landing{3, 3}, sink{8, 0};
    auto &driver = mesh.cell(source, "transit_driver", {{"O", true}});
    auto &load = mesh.cell(sink, "transit_sink", {{"I0", false}});
    auto &net = mesh.net(driver, "O", load, "I0", "transit_owner");
    auto task = mesh.task(net, driver, load);
    Route original{mesh.pin(source, output_local, true),
                   mesh.jump(source, departure, output_local, 70, 7, true),
                   mesh.jump(departure, takeoff, 70, 71, 7),
                   mesh.jump(takeoff, landing, 71, 72, 7, false, joint),
                   mesh.jump(landing, sink, 72, 73, 7)};
    mesh.ground(original, sink, 73);
    Route bypass{original[0], original[1], original[2],
                 mesh.jump(takeoff, landing, 71, 72, 8)};
    bypass.insert(bypass.end(), original.end() - 3, original.end());
    const auto binding = mesh.store(task, original);
    return {std::move(task), std::move(original), std::move(bypass), binding};
}
// Place a JOINT owner with a free bypass from its retained GAP boundary.
// Called by checkDriverPreemption().

// Run Moving Trunks through fixed-driver Docking with one blocked first Takeoff.
// Used by case42() for cut, repair and failure checks.
void checkDriverPreemption(TakeoffBlocker blocker)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{1, 4}, relay{3, 4}, anchor{6, 4}, sink{9, 4};
    auto task = connection(mesh, source, sink);
    task.from->outline.fixed = true;
    const bool joint_only = blocker == TakeoffBlocker::joint;
    auto proposed = joint_only ? mesh.line({source, anchor, sink})
                               : mesh.line({source, relay, anchor, sink});
    constexpr int joint = 303;
    if (joint_only)
    {
        auto &type = *mesh.tile(source).cb_type;
        type.local_src[output_local].nodes.clearBit(proposed[1].jump);
        mesh.arc(source, CB_NODE_LOCAL, output_local, CB_NODE_JOINT, joint);
        mesh.arc(source, CB_NODE_JOINT, joint, CB_NODE_SRC, proposed[1].jump);
        proposed[1].joint = joint;
    }

    else
    {
        mesh.tile(relay).cb_type->dst_src[landing_node].nodes.clearBit(proposed[2].jump);
        mesh.arc(relay, CB_NODE_DST, landing_node, CB_NODE_LOCAL, 306);
        mesh.arc(relay, CB_NODE_LOCAL, 306, CB_NODE_LOCAL, 307);
        if (blocker != TakeoffBlocker::disconnected)
            mesh.arc(relay, CB_NODE_LOCAL, 307, CB_NODE_SRC, proposed[2].jump);
    }

    const auto owner = joint_only
        ? occupyTakeoffJoint(mesh, source, joint)
        : occupyJump(mesh, proposed[1]);
    owner.task.net->route_protected = blocker == TakeoffBlocker::protected_src;
    std::optional<Task> sibling;
    Route sibling_path;
    if (blocker == TakeoffBlocker::no_repair)
    {
        const Coord fork{1, 0}, peer_sink{2, 1};
        auto &load = mesh.cell(peer_sink, "transit_peer", {{"I0", false}});
        mesh.net(*owner.task.from, "O", load, "I0", "transit_owner");
        sibling = mesh.task(*owner.task.net, *owner.task.from, load);
        sibling->fanout = true;
        Route branch{mesh.jump(fork, peer_sink, 70, 76, 10)};
        mesh.ground(branch, peer_sink, 76);
        mesh.finalize();
        mesh.router.fanout_stage = true;
        require(mesh.router.routeFanoutTask(*sibling), "cannot seed the sibling at the upstream fork");
        sibling_path = mesh.route(*sibling);
        mesh.router.fanout_stage = false;
        const auto &bypass = owner.bypass[owner.bypass.size() - 4];
        mesh.tile(bypass.from).cb_type->dst_src[bypass.local].nodes.clearBit(bypass.jump);
    }

    mesh.finalize();
    if (joint_only)
        require(mesh.tile(source).cb.joint_busy.nodes.testBit(joint) &&
                    !mesh.tile(source).cb.src_busy.nodes.testBit(proposed[1].jump) &&
                    !mesh.tile(anchor).cb.dst_busy.nodes.testBit(landing_node),
                "the JOINT fixture also blocked the requested physical jump");
    mesh.router.route_preemption_enabled = true;
    std::string reason;
    const auto before = work(Engine::docking_forward);
    mesh.router.route_progress_stage = pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
    mesh.router.moving_stage = mesh.router.moving_trunks_stage = true;
    const bool routed = mesh.router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(work(Engine::docking_forward) > before, "Moving Trunks skipped driver Docking");
    if (blocker == TakeoffBlocker::no_repair)
    {
        const auto &queued = mesh.router.repair_restart_todo;
        require(routed && !mesh.router.route_stage_failed && mesh.router.routeTaskIsComplete(task) &&
                    mesh.router.routeTaskIsComplete(*sibling) && mesh.router.route_stats.preempt_success == 1,
                "failed Repair interrupted the requester or its victim's completed sibling");
        expectPath(mesh.route(*sibling), sibling_path);
        require(queued.size() == 1 && queued.front().fanout &&
                    pnr::route_detail::sameRouteTask(queued.front(), owner.task),
                "Moving Trunks must queue only the cut load as a Fanout");
        mesh.audit();
        const auto &bypass = owner.bypass[owner.bypass.size() - 4];
        mesh.arc(bypass.from, CB_NODE_DST, bypass.local, CB_NODE_SRC, bypass.jump);
        mesh.finalize();
        std::vector<Task> moving_retries;
        const auto result = mesh.router.routeRepairRestarts("Moving Trunks", 5, true, nullptr, moving_retries);
        require(!result.failed && result.attempted == 1 && result.completed == 1 && mesh.router.repair_restart_todo.empty() &&
                    mesh.router.routeTaskIsComplete(owner.task) && mesh.router.routeTaskIsComplete(*sibling),
                "the failed load did not finish its single retry after the bypass opened");
        expectPath(mesh.route(*sibling), sibling_path);
        expectPath(mesh.route(task), proposed);
    }

    else if (blocker == TakeoffBlocker::protected_src || blocker == TakeoffBlocker::disconnected)
    {
        require(!routed && !mesh.router.routeTaskIsComplete(task) &&
                    mesh.router.route_stats.preempt_success == 0,
                "driver Docking cut a protected route or cut without reaching the anchor");
        expectPath(mesh.route(owner.task), owner.original);
    }

    else
    {
        require(routed, reason);
        expectPath(mesh.route(task), proposed);
        expectPath(mesh.route(owner.task), owner.bypass);
        if (joint_only)
            require(mesh.route(task)[1].joint == joint,
                    "the completed Takeoff did not use the contested JOINT");
        require(mesh.router.route_stats.preempt_success == 1 &&
                    task.from->coord == source && mesh.router.pending_route_todo.empty(),
                "driver Docking did not finish the requester and its transit repair in place");
    }

    mesh.audit();
}
// Verify the exact Takeoff, its victim's GAP, and the ordinary restart queue.
// Called by case42() for SRC, JOINT and protected controls.

} // namespace

// Require a complete driver Docking path before cutting an occupied first Takeoff.
// Used by runRoutingEngineRegression() for 4.2_docking_driver_preemption.
void case42()
{
    checkDriverPreemption(TakeoffBlocker::src);
    checkDriverPreemption(TakeoffBlocker::joint);
    checkDriverPreemption(TakeoffBlocker::protected_src);
    checkDriverPreemption(TakeoffBlocker::disconnected);
    checkDriverPreemption(TakeoffBlocker::no_repair);
}

} // namespace routing_engines
