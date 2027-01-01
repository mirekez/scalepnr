#include "Mesh.h"
#include "FastSearchReplacement.h"

namespace routing_engines
{

// Check blocked exits, reverse work and successful replacement through the shared Forward trace.
// Called by runRoutingEngineRegression() for 5.9_replacement_skips_blocked_bridged_exit.
void case59()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord origin{4, 4};
    constexpr int blocked_joint = 70, free_joint = 71, extra_joint = 72;
    const auto direct = mesh.jump(origin, {5, 4}, anchor_node);
    const auto blocked = mesh.jump(origin, {5, 4}, output_local, 81, 1, true);
    const auto free = mesh.jump(origin, {6, 4}, output_local, 82, 2, true);
    mesh.arc(origin, CB_NODE_DST, anchor_node, CB_NODE_JOINT, blocked_joint);
    mesh.arc(origin, CB_NODE_JOINT, blocked_joint, CB_NODE_JOINT, extra_joint);
    mesh.arc(origin, CB_NODE_JOINT, extra_joint, CB_NODE_SRC, blocked.jump);
    mesh.arc(origin, CB_NODE_DST, anchor_node, CB_NODE_JOINT, free_joint);
    mesh.arc(origin, CB_NODE_JOINT, free_joint, CB_NODE_SRC, free.jump);
    mesh.arc(direct.to, CB_NODE_DST, direct.dst, CB_NODE_LOCAL, input_local);
    mesh.arc(blocked.to, CB_NODE_DST, blocked.dst, CB_NODE_LOCAL, input_local);
    mesh.arc(free.to, CB_NODE_DST, free.dst, CB_NODE_LOCAL, input_local);
    mesh.tile({5, 4}).cb.dst_busy.nodes.setBit(blocked.dst);
    const auto task = connection(mesh, origin, free.to);
    mesh.finalize();

    auto &tile = mesh.tile(origin);
    std::vector<int> traced;
    std::vector<int> inspected;
    // Check resolved physical arrivals while the selector still holds only an SRC number.
    // Called by visitAllLocalForward() for the bridged exits in this fixture.
    // Each resolved destination has a distinct DST lease.
    const auto physical_exit_available = [&](int src)
    {
        inspected.push_back(src);
        Device::JumpTargetCursor cursor;
        TileJumpTarget arrival;
        while (Device::current().nextJumpTarget(tile, src, cursor, arrival))
            if (!arrival.tile->cb.dst_busy.nodes.testBit(arrival.dst_node))
                return true;
        return false;
    };
    // Refuse the direct continuation and accept only the free bridged exit.
    // Called by visitAllForwardTransit() after it selects an eligible departure.
    const auto trace = [&](int src, const pnr::CrossbarPath *path)
    {
        traced.push_back(src);
        if (src != free.jump)
            return false;
        require(path && path->bridge.node == free_joint, "the selected SRC lost its JOINT path");
        return true;
    };
    bool cutoff = false;
    const bool routed = pnr::visitAllForwardTransit(*tile.cb_type, {1, 0}, CB_NODE_DST, anchor_node, {}, {}, tile.cb.src_busy.nodes,
                trace, [] { return false; }, pnr::CrossbarTransit::all,
                physical_exit_available, {1, &cutoff});
    require(routed, "the later eligible exit was not searched (inspected=" +
                    std::to_string(inspected.size()) + ", traced=" + std::to_string(traced.size()) + ")");
    require(inspected == std::vector{blocked.jump, free.jump}, "the bridged exits were not checked in order");
    require(traced == std::vector{direct.jump, free.jump}, "the leased arrival triggered a bridged trace");
    require(!cutoff, "a blocked exit requested a deeper STEP");
    mesh.tile(blocked.to).cb.dst_busy.nodes.clearBit(blocked.dst);
    traced.clear();
    require(pnr::visitAllForwardTransit(*tile.cb_type, {1, 0}, CB_NODE_DST, anchor_node, {}, {}, tile.cb.src_busy.nodes,
                            trace, [] { return false; }, pnr::CrossbarTransit::all,
                            physical_exit_available, {1, &cutoff}) && cutoff &&
                traced == std::vector{direct.jump, free.jump},
            "the newly available two-JOINT exit did not request another STEP");

    const rtl::NetRouteBinding binding{.from = task.from, .to = task.to,
                                      .from_port = task.from_port, .to_port = task.to_port};
    auto &sink = mesh.tile(free.to);
    tile.cb.joint_busy.nodes.setBit(free_joint);
    tile.cb.src_busy.nodes.setBit(free.jump);
    sink.cb.dst_busy.nodes.setBit(free.dst);
    pnr::RouteMasksByTile released, claimed;
    released[origin][CB_NODE_JOINT].setBit(free_joint);
    released[origin][CB_NODE_SRC].setBit(free.jump);
    released[free.to][CB_NODE_DST].setBit(free.dst);
    claimed[blocked.to][CB_NODE_DST].setBit(blocked.dst);
    const auto before = tile.cb;
    const auto before_sink = sink.cb;
    Route route;
    pnr::ReplacementProofWork diagnostic;
    // Run through the public replacement root while keeping the incumbent's live leases in place.
    // Called by case59() for the depth, requester claim and successful release checks.
    const auto replace = [&](size_t depth)
    {
        size_t work = 64;
        const bool joined = pnr::visitAllFastReplacementPaths({origin, CB_NODE_DST, anchor_node},
            {free.to, CB_NODE_LOCAL, input_local}, binding, released, claimed, {}, route,
            work, [] { return false; }, depth, &diagnostic, {});
        require(work < 64 && work > 0, "replacement skipped or exhausted its state allowance");
        require(before.src_busy == tile.cb.src_busy && before.dst_busy == tile.cb.dst_busy &&
                before.joint_busy == tile.cb.joint_busy && before_sink.dst_busy == sink.cb.dst_busy &&
                before.route_visits == tile.cb.route_visits && before_sink.route_visits == sink.cb.route_visits,
                "a projected search modified the live Crossbars");
        return joined;
    };
    require(!replace(1) && route.empty(), "a JOINT and JUMP fit into one STEP level");
    claimed[origin][CB_NODE_JOINT].setBit(free_joint);
    require(!replace(2) && route.empty(), "a requester claim lost priority over the release");
    claimed[origin][CB_NODE_SRC].setBit(direct.jump);
    diagnostic = {};
    require(!replace(12) && route.empty(), "a blocked origin reached the remote input");
    require(diagnostic.reverse_nodes == 0, "a blocked origin scanned the remote component");
    claimed[origin][CB_NODE_SRC].clearBit(direct.jump);
    diagnostic = {};
    require(!replace(12) && route.empty() && diagnostic.disconnected_target,
            "an available JUMP skipped the isolated input check");
    claimed[origin][CB_NODE_JOINT].clearBit(free_joint);
    require(replace(2) && route.size() == 4 &&
            route[0].from_node == anchor_node && route[0].to_node == free_joint &&
            route[1].to_node == free.jump && route[2].route_jump == free.jump &&
            route[2].to_node == free.dst && route[3].to_node == input_local,
            "the projected forward trace lost the JOINT, JUMP or exact Landing");
}

} // namespace routing_engines
