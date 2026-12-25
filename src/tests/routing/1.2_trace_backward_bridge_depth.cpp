#include "Mesh.h"
#include "FastSearch.h"
#include "Crossbar.h"

namespace routing_engines
{

void case12BridgeDepth()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{4, 4}, relay{6, 4}, sink{8, 4};
    constexpr int layers = 6, lanes = 6, first_joint = 40;
    auto task = connection(mesh, source, sink);
    const Wire source_pin = mesh.pin(source, output_local, true);
    const Wire takeoff = mesh.jump(source, relay, output_local, anchor_node, 0, true);
    const Wire alternate = mesh.jump(source, relay, output_local, anchor_node, 1, true);
    const Wire onward = mesh.jump(relay, sink, anchor_node, anchor_node, 0, false, first_joint);
    auto &tile = mesh.tile(relay);
    tile.cb_type->joint_src[first_joint].nodes.clearBit(onward.jump);
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.arc(relay, CB_NODE_DST, anchor_node, CB_NODE_JOINT, first_joint + lane);
        for (int layer = 1; layer < layers; ++layer)
            for (int previous = 0; previous < lanes; ++previous)
                mesh.arc(relay, CB_NODE_JOINT, first_joint + (layer - 1) * lanes + previous,
                         CB_NODE_JOINT, first_joint + layer * lanes + lane);
        mesh.arc(relay, CB_NODE_JOINT, first_joint + (layers - 1) * lanes + lane,
                 CB_NODE_SRC, onward.jump);
    }
    Route landing;
    mesh.ground(landing, sink, anchor_node);
    mesh.finalize();
    const auto reverse = pnr::CrossbarTraversal::backwardMasks(*tile.cb_type);
    const auto reject_exit = [&](bool backward)
    {
        int calls = 0, checks = 0;
        constexpr int check_limit = 2 * layers * lanes + 16;
        const auto stopped = [&] { return ++checks > check_limit; };
        const auto reject = [&](int exit, const pnr::CrossbarPath *path)
        {
            ++calls;
            require(exit == (backward ? anchor_node : onward.jump) && path && path->depth == layers,
                    "the relay did not offer its shortest JOINT chain");
            return false;
        };
        // Reject the only exit regardless of which of the six lanes reaches it.
        // Called by both directions of the relay scan.
        const bool accepted = backward
            ? pnr::visitBackwardTransit(*tile.cb_type, reverse, nullptr, {-2, 0}, onward.jump,
                                        {}, {}, reject, stopped)
            : pnr::fastSearch(*tile.cb_type, {2, 0}, CB_NODE_DST, anchor_node,
                              {}, {}, tile.cb_type->dst_src.get(anchor_node).nodes, reject, stopped);
        require(!accepted && calls == 1 && checks <= check_limit,
                "a rejected exit caused repeated visits in the same Crossbar scan");
    };
    // Count attempts and bound traversal work independently for each direction.
    // Called by case12BridgeDepth() before the full reverse trace.
    reject_exit(false);
    reject_exit(true);
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    std::vector<int> reached;
    const auto before = tile.cb.joint_busy.nodes;
    const auto trace = pnr::traceBackwardToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
        sink, index, [&](Tile &candidate, int src, pnr::BackwardTakeoffChoice &choice)
        {
            if (candidate.coord != source)
                return false;
            require(tile.cb.dst_busy.nodes.testBit(anchor_node) &&
                    tile.cb.src_busy.nodes.testBit(onward.jump),
                    "driver callback ran outside the parent transit leases");
            for (int layer = 0; layer < layers; ++layer)
                require(tile.cb.joint_busy.nodes.testBit(first_joint + layer * lanes),
                        "driver callback lost an active JOINT");
            reached.push_back(src);
            choice.local = output_local;
            return reached.size() == 2;
        }, {}, nullptr, nullptr, 32768, {}, Engine::moving_trunk);
    // Reject the first driver lane and check the parent's live chain during both visits.
    // Called by the backward Takeoff probe while the relay's localSearch() is active.
    // Each layer occupies a distinct JOINT in the six-level chain.
    require(reached.size() == 2 && reached[0] != reached[1] &&
            std::ranges::find(reached, takeoff.jump) != reached.end() &&
            std::ranges::find(reached, alternate.jump) != reached.end() &&
            trace.source_src == reached.back(), "rejected driver lane was repeated or committed");
    require(tile.cb.joint_busy.nodes == before && !tile.cb.dst_busy.nodes.testBit(anchor_node) &&
            !tile.cb.src_busy.nodes.testBit(onward.jump), "parent leases survived the search");
    require(trace.success && trace.expanded < 12,
            "the short depth pass exhausted the trace by retrying the same DST");
    Route selected{source_pin};
    selected.insert(selected.end(), trace.fragments.begin(), trace.fragments.end());
    mesh.store(task, std::move(selected));
    const auto &routed = mesh.route(task);
    require(std::ranges::count_if(routed, [](const Wire &wire) { return wire.from != wire.to; }) == 2,
            "the reverse trace did not finish through the two physical JUMPs");
    mesh.audit();
}
// Deepen the backward trace after one bridge reaches its hop limit.
// Called by runRoutingEngineRegression() for 1.2_trace_backward_bridge_depth.
// Each directed JOINT hop contributes a distinct arc to the relay topology.

} // namespace routing_engines
