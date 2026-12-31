#include "Mesh.h"
#include "FastSearch.h"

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
// Place a JOINT owner with a free bypass from its retained GAP boundary.
// Called by checkDriverPreemption().
Transit occupyTakeoffJoint(Mesh &mesh, Coord takeoff, int joint)
{
    const Coord source{0, 0}, departure{1, 0}, anchor{3, 3}, sink{8, 0};
    auto &driver = mesh.cell(source, "transit_driver", {{"O", true}});
    auto &load = mesh.cell(sink, "transit_sink", {{"I0", false}});
    auto &net = mesh.net(driver, "O", load, "I0", "transit_owner");
    auto task = mesh.task(net, driver, load);
    Route original{mesh.pin(source, output_local, true),
                   mesh.jump(source, departure, output_local, 70, 7, true),
                   mesh.jump(departure, takeoff, 70, 71, 7),
                   mesh.jump(takeoff, anchor, 71, 72, 7, false, joint),
                   mesh.jump(anchor, sink, 72, 73, 7)};
    mesh.ground(original, sink, 73);
    Route bypass{original[0], original[1], original[2],
                 mesh.jump(takeoff, anchor, 71, 72, 8)};
    bypass.insert(bypass.end(), original.end() - 3, original.end());
    const auto binding = mesh.store(task, original);
    return {std::move(task), std::move(original), std::move(bypass), binding};
}

// Run Moving Trunks through fixed-driver RouteEndpoints with one blocked first Takeoff.
// Used by case42() for cut, repair and failure checks.
// Verify the exact Takeoff and victim replacement, including skipped disconnected joins.
// Called by case42() for SRC, JOINT and protected controls.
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
        mesh.tile(relay).cb_type->dst_src[anchor_node].nodes.clearBit(proposed[2].jump);
        mesh.arc(relay, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, 306);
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
        sibling_path = traceToDriver(mesh.route(*sibling));
        mesh.router.fanout_stage = false;
        const auto &bypass = owner.bypass[owner.bypass.size() - 4];
        mesh.tile(bypass.from).cb_type->dst_src[bypass.local].nodes.clearBit(bypass.jump);
    }

    mesh.finalize();
    if (joint_only)
        require(mesh.tile(source).cb.joint_busy.nodes.testBit(joint) &&
                    !mesh.tile(source).cb.src_busy.nodes.testBit(proposed[1].jump) &&
                    !mesh.tile(anchor).cb.dst_busy.nodes.testBit(anchor_node),
                "the JOINT fixture also blocked the requested physical jump");
    mesh.router.route_preemption_enabled = true;
    std::string reason;
    const auto before = work(Engine::forward_join);
    mesh.router.route_progress_stage = pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
    mesh.router.moving_stage = mesh.router.moving_trunks_stage = true;
    const bool routed = mesh.router.moveUnfinishedTrunk(task, nullptr, &reason);
    const auto join_work = work(Engine::forward_join) - before;
    if (blocker == TakeoffBlocker::disconnected)
        require(join_work == 0, "Moving Trunks searched a disconnected driver join");
    else
        require(join_work > 0, "Moving Trunks skipped a reachable driver join");
    if (blocker == TakeoffBlocker::no_repair)
    {
        require(!routed && !mesh.router.routeTaskIsComplete(task) &&
                    mesh.router.routeTaskIsComplete(*sibling) && mesh.router.route_stats.preempt_success == 0,
                "preemption accepted a candidate without a victim replacement");
        expectPath(mesh.route(owner.task), owner.original);
        expectPath(mesh.route(*sibling), sibling_path);
    }

    else if (blocker == TakeoffBlocker::protected_src || blocker == TakeoffBlocker::disconnected)
    {
        require(!routed && !mesh.router.routeTaskIsComplete(task) &&
                    mesh.router.route_stats.preempt_success == 0,
                "driver RouteEndpoints cut a protected route or cut without reaching the anchor");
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
                "driver RouteEndpoints did not finish the requester and its transit repair in place");
    }

    mesh.audit();
}

// Require the occupied Takeoff to stay within the driver's overshoot bounds.
// Called by case42() with a closer angle that would escape those bounds.
void checkOccupiedTakeoffOvershoot()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{1, 4}, first{2, 4}, relay{2, 5}, anchor{3, 4};
    constexpr Coord near_detour{5, 4}, far_detour{9, 4};
    const auto start = mesh.jump(driver, first, output_local, anchor_node, 0, true);
    const auto owner = occupyJump(mesh, start);
    Route expected{start, mesh.jump(first, relay, anchor_node),
        mesh.jump(relay, anchor, anchor_node)};
    mesh.ground(expected, anchor, anchor_node);

    mesh.jump(first, near_detour, anchor_node);
    mesh.jump(near_detour, far_detour, anchor_node);
    mesh.jump(far_detour, anchor, anchor_node);
    mesh.finalize();

    size_t remaining = 64;
    Route prefix;
    require(pnr::visitTakeoff(pnr::TakeoffNearby{
        .anchor = {mesh.tile(driver), NodeMask{0, 1} << output_local,
         mesh.tile(anchor), anchor_node, prefix, remaining},
        .occupied_takeoff = [&](const Wire &candidate, bool)
        {
            return candidate.jump == start.jump && candidate.to == start.to &&
                candidate.dst == start.dst;
        }}), "the occupied Takeoff did not reach the exact anchored DST");
    prefix.insert(prefix.end(), expected.end() - 2, expected.end());
    expectPath(prefix, expected);
    expectPath(mesh.route(owner.task), owner.original);
    mesh.audit();
}

// Keep an unrelated JOINT owner out of an occupied JUMP replacement whenever a free arc exists.
// Called by case42().
void checkTakeoffJointChoice()
{
    using namespace fpga;
    Mesh mesh(6, 6);
    constexpr Coord driver{2, 2}, target{3, 2};
    constexpr int first = 2, second = 3;
    const auto jump = mesh.jump(driver, target, output_local, anchor_node, 0, true, first);
    mesh.arc(driver, CB_NODE_LOCAL, output_local, CB_NODE_JOINT, second);
    mesh.arc(driver, CB_NODE_JOINT, second, CB_NODE_SRC, jump.jump);
    mesh.arc(target, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, input_local);
    mesh.finalize();
    auto &source = mesh.tile(driver);
    source.cb.src_busy.nodes.setBit(jump.jump);
    mesh.tile(target).cb.dst_busy.nodes.setBit(jump.dst);
    // Read the proposed JOINT for the same occupied SRC and DST without committing a cut.
    // Called by checkTakeoffJointChoice() for each change in local occupancy.
    const auto chosen_joint = [&]
    {
        int choice = -2;
        const bool found = pnr::visitTakeoff(pnr::TakeoffJump{
            {&source, CB_NODE_LOCAL, output_local}, target, [] { return false; },
            [&](const Wire &candidate, Tile &arrival)
            {
                if (candidate.jump != jump.jump || &arrival != &mesh.tile(target))
                    return pnr::TakeoffDecision::skip;
                choice = candidate.joint;
                return pnr::TakeoffDecision::accept;
            }});
        require(found, "the occupied JUMP must remain available for a replacement proof");
        return choice;
    };
    const int original = chosen_joint();
    require(original == first || original == second, "Takeoff skipped both wired JOINTs");
    const int alternate = original == first ? second : first;
    source.cb.joint_busy.nodes.setBit(original);
    require(chosen_joint() == alternate, "Takeoff requested an occupied JOINT despite a free alternative");
    source.cb.joint_busy.nodes.setBit(alternate);
    require(chosen_joint() == original, "Takeoff lost its occupied fallback when both JOINTs were busy");
}

// Reproduce the shared occupied JOINT in the Example 1 search for 31332.A[0].
// Called by case42().
void checkSharedTakeoffRejection()
{
    using namespace fpga;
    using pnr::TakeoffDecision;
    Mesh mesh(6, 6);
    constexpr Coord driver{2, 2}, near{3, 2}, far{4, 2};
    constexpr int shared = 2, alternate = 3;
    const auto first = mesh.jump(driver, near, output_local, anchor_node, 0, true, shared);
    const auto second = mesh.jump(driver, far, output_local, anchor_node, 0, true, shared);
    mesh.arc(driver, CB_NODE_LOCAL, output_local, CB_NODE_JOINT, alternate);
    mesh.arc(driver, CB_NODE_JOINT, alternate, CB_NODE_SRC, second.jump);
    mesh.arc(near, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, input_local);
    mesh.arc(far, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, input_local);
    mesh.finalize();
    auto &source = mesh.tile(driver);
    source.cb.joint_busy.nodes.setBit(shared);
    source.cb.joint_busy.nodes.setBit(alternate);
    // Mesh::jump also connects the LOCAL to the protected background lane.
    const int background = jumpIndexForDelta(1, 0, 15);
    // Check the second path after rejecting or skipping the first JUMP.
    // Called by checkSharedTakeoffRejection() with fresh search state each time.
    const auto check = [&](TakeoffDecision first_result, int expected)
    {
        int attempts = 0;
        const bool accepted = pnr::visitTakeoff(pnr::TakeoffJump{
            {&source, CB_NODE_LOCAL, output_local}, far,
            [] { return false; }, [&](const Wire &wire, Tile &)
            {
                if (wire.jump == background)
                    return TakeoffDecision::skip;
                if (++attempts == 1)
                {
                    require(wire.jump == first.jump && wire.joint == shared,
                            std::format("expected SRC_{} through JOINT_{}, got SRC_{} through JOINT_{}",
                                        first.jump, shared, wire.jump, wire.joint));
                    return first_result;
                }
                require(wire.jump == second.jump && wire.joint == expected,
                        "the second JUMP used the wrong JOINT after the first decision");
                return TakeoffDecision::accept;
            }});
        require(accepted && attempts == 2, std::format(
            "expected two SRCs, got {} after first result {}", attempts, int(first_result)));
    };
    check(TakeoffDecision::reject, alternate);
    check(TakeoffDecision::skip, shared);
    NodeMask reserved;
    reserved.setBit(shared);
    require(pnr::visitTakeoff(pnr::TakeoffJump{
        {&source, CB_NODE_LOCAL, output_local}, far, [] { return false; },
        [&](const Wire &wire, Tile &)
        {
            if (wire.jump == background)
                return TakeoffDecision::skip;
            require(wire.jump == second.jump && wire.joint == alternate,
                    "a JOINT reserved for a packed input cannot be offered for preemption");
            return TakeoffDecision::accept;
        }, reserved}), "excluding the reserved JOINT lost the independent path");
}

} // namespace

// Verify driver Takeoff selection and require a complete route before replacing an incumbent.
// Called by runRoutingEngineRegression() for 4.2_driver_takeoff_preemption.
void case42()
{
    checkTakeoffJointChoice();
    checkSharedTakeoffRejection();
    checkOccupiedTakeoffOvershoot();
    checkDriverPreemption(TakeoffBlocker::src);
    checkDriverPreemption(TakeoffBlocker::joint);
    checkDriverPreemption(TakeoffBlocker::protected_src);
    checkDriverPreemption(TakeoffBlocker::disconnected);
    checkDriverPreemption(TakeoffBlocker::no_repair);
}

} // namespace routing_engines
