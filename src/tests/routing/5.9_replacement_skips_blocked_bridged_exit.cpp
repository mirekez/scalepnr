#include "Mesh.h"

namespace routing_engines
{

void case59()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord origin{4, 4};
    constexpr int blocked_joint = 70, free_joint = 71;
    const auto direct = mesh.jump(origin, {5, 4}, landing_node);
    const auto blocked = mesh.jump(origin, {5, 4}, output_local, 81, 1, true);
    const auto free = mesh.jump(origin, {6, 4}, output_local, 82, 2, true);
    mesh.arc(origin, CB_NODE_DST, landing_node, CB_NODE_JOINT, blocked_joint);
    mesh.arc(origin, CB_NODE_JOINT, blocked_joint, CB_NODE_SRC, blocked.jump);
    mesh.arc(origin, CB_NODE_DST, landing_node, CB_NODE_JOINT, free_joint);
    mesh.arc(origin, CB_NODE_JOINT, free_joint, CB_NODE_SRC, free.jump);
    mesh.arc(blocked.to, CB_NODE_DST, blocked.dst, CB_NODE_LOCAL, input_local);
    mesh.arc(free.to, CB_NODE_DST, free.dst, CB_NODE_LOCAL, input_local);
    mesh.tile({5, 4}).cb.dst_busy.nodes.setBit(blocked.dst);
    mesh.finalize();

    auto &tile = mesh.tile(origin);
    std::vector<int> traced;
    std::vector<int> inspected;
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
    // Check resolved physical arrivals while the selector still holds only an SRC number.
    // Called by fastSearch() for the bridged exits in this fixture.
    // Each resolved destination has a distinct DST lease.
    const auto trace = [&](int src, const pnr::CrossbarPath *path)
    {
        traced.push_back(src);
        if (src != free.jump)
            return false;
        require(path && path->bridge.node == free_joint, "the selected SRC lost its JOINT path");
        return true;
    };
    // Refuse the direct continuation and accept only the free bridged exit.
    // Called by fastSearch() after it selects an eligible departure.
    const bool routed = pnr::fastSearch(*tile.cb_type, {1, 0}, CB_NODE_DST, landing_node, {}, {}, tile.cb.src_busy.nodes,
                trace, [] { return false; }, pnr::CrossbarTransit::all, [] { return false; },
                physical_exit_available);
    require(routed, "the later eligible exit was not searched (inspected=" +
                    std::to_string(inspected.size()) + ", traced=" + std::to_string(traced.size()) + ")");
    require(inspected == std::vector{blocked.jump, free.jump}, "the bridged exits were not checked in order");
    require(traced == std::vector{direct.jump, free.jump}, "the leased arrival triggered a bridged trace");
}
// Verify that physical arrival checks can rule out bridged exits before constructing their paths.
// Called by runRoutingEngineRegression() for 5.9_replacement_skips_blocked_bridged_exit.

} // namespace routing_engines
