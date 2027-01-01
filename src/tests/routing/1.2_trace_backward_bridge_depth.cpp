#include "Mesh.h"
#include "FastSearch.h"
#include "Crossbar.h"

namespace routing_engines
{

// A relay reached with too little STEP depth may still work through a shorter approach.
// Called by case12BridgeDepth().
static void checkShorterApproach()
{
    using namespace fpga;
    CBType cb;
    constexpr int src = 16, dst = 32;
    cb.joint_src[1].nodes.setBit(src);
    cb.joint_src[9].nodes.setBit(src);
    cb.joint_joint[2].nodes.setBit(1);
    cb.joint_joint[3].nodes.setBit(2);
    cb.joint_joint[3].nodes.setBit(9);
    cb.joint_joint[4].nodes.setBit(3);
    cb.joint_joint[5].nodes.setBit(4);
    cb.dst_joint[dst].nodes.setBit(5);
    cb.rebuildOutgoingSrcs();
    const auto reverse = cb.buildBackwardMasks();
    bool cutoff = false;
    int calls = 0;
    const auto accept = [&](int reached, const pnr::CrossbarPath *path)
    {
        ++calls;
        return reached == dst && path && path->depth == 4 &&
               path->previous->previous->previous->bridge.node == 9;
    };
    const bool found = pnr::visitAllBackwardTransit(cb, reverse, nullptr, {}, src, {}, {}, accept,
        [] { return false; }, pnr::CrossbarTransit::bridged, {4, &cutoff});
    require(found && calls == 1, "a deeper approach to JOINT 3 hid the four-relay path via JOINT 9");
}

// Check that a skipped arc at JOINT 4 remains available via the shorter JOINT 9 approach.
// Called by case12BridgeDepth() for a parent shortcut and for a cycle.
static void checkSkippedPredecessor(bool cycle)
{
    using namespace fpga;
    CBType cb;
    constexpr int src = 16, dst = 32;
    cb.joint_src[1].nodes.setBit(src);
    cb.joint_src[9].nodes.setBit(src);
    cb.joint_joint[2].nodes.setBit(1);
    if (cycle)
    {
        cb.joint_joint[8].nodes.setBit(2);
        cb.joint_joint[10].nodes.setBit(8);
        cb.joint_joint[3].nodes.setBit(10);
        cb.joint_joint[3].nodes.setBit(4);
    }
    else
    {
        cb.joint_joint[3].nodes.setBit(2);
        cb.joint_joint[5].nodes.setBit(4);
    }
    cb.joint_joint[4].nodes.setBit(3);
    cb.joint_joint[4].nodes.setBit(9);
    cb.joint_joint[5].nodes.setBit(3);
    cb.joint_joint[6].nodes.setBit(5);
    cb.joint_joint[7].nodes.setBit(6);
    cb.dst_joint[dst].nodes.setBit(7);
    cb.rebuildOutgoingSrcs();
    const auto reverse = cb.buildBackwardMasks();
    const std::vector<int> expected = cycle ? std::vector{7, 6, 5, 3, 4, 9} : std::vector{7, 6, 5, 4, 9};
    std::vector<int> chain;
    bool cutoff = false;
    // Collect the exact chain in signal order, including any unwanted extra callbacks.
    // Called by visitAllBackwardTransit() for the two depth limits below.
    // The ordered predecessor links cannot be recovered from a membership mask.
    const auto accept = [&](int reached, const pnr::CrossbarPath *path)
    {
        for (; path; path = path->previous)
            chain.push_back(path->bridge.node);
        return reached == dst;
    };
    // Trace the same graph with only the available STEP depth changed.
    // Called by checkSkippedPredecessor() before and at the first feasible depth.
    const auto search = [&](size_t limit)
    {
        return pnr::visitAllBackwardTransit(cb, reverse, nullptr, {}, src, {}, {}, accept,
            [] { return false; }, pnr::CrossbarTransit::bridged, {limit, &cutoff});
    };
    require(!search(expected.size() - 1) && cutoff && chain.empty(), "over-depth chain reached the DST");
    require(search(expected.size()) && chain == expected,
            cycle ? "an active ancestor hid the short route" : "a parent shortcut hid the short route");
}

// Preserve the JUMP heading across relay depths and try the shorter path to the selected DST.
// Called by case12BridgeDepth().
static void checkReverseRelayOrder()
{
    using namespace fpga;
    CBType cb;
    constexpr int src = 3136, preferred = 3075, other = 261;
    cb.local_src[140].nodes.setBit(src);
    cb.local_src[165].nodes.setBit(src);
    cb.local_local[183].nodes.setBit(140);
    cb.joint_local[1].nodes.setBit(183);
    cb.joint_local[1].nodes.setBit(165);
    cb.dst_joint[preferred].nodes.setBit(1);
    cb.dst_local[other].nodes.setBit(140);
    cb.rebuildOutgoingSrcs();
    const auto reverse = cb.buildBackwardMasks();
    pnr::DirectionMasks directions;
    directions[CBType::hopDirectionIndex({1, 0})].nodes.setBit(preferred);
    directions[CBType::hopDirectionIndex({-1, 0})].nodes.setBit(other);
    int calls = 0;
    const auto reject_first = [&](int dst, const pnr::CrossbarPath *path)
    {
        if (++calls == 1)
        {
            require(dst == preferred && path && path->depth == 2 && path->bridge.node == 1 &&
                    path->previous->bridge.node == 165, "the preferred DST lost its short path");
            return false;
        }
        return dst == other && path && path->depth == 1 && path->bridge.node == 140;
    };
    require(pnr::visitAllBackwardTransit(cb, reverse, &directions, {1, 0}, src, {}, {}, reject_first,
                [] { return false; }, pnr::CrossbarTransit::bridged, {3, nullptr}) && calls == 2,
            "a rejected DST was retried through another relay or hid the next direction");
}

// Check converging reverse paths and deepen the trace after a bridge reaches its hop limit.
// Called by runRoutingEngineRegression() for 1.2_trace_backward_bridge_depth.
// Each directed JOINT hop contributes a distinct arc to the relay topology.
void case12BridgeDepth()
{
    using namespace fpga;
    checkShorterApproach();
    checkSkippedPredecessor(false);
    checkSkippedPredecessor(true);
    checkReverseRelayOrder();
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
    // Count attempts and bound traversal work independently for each direction.
    // Called by case12BridgeDepth() before the full reverse trace.
    const auto reject_exit = [&](bool backward)
    {
        int calls = 0, checks = 0;
        constexpr int check_limit = 2 * layers * lanes + 16;
        const auto stopped = [&] { return ++checks > check_limit; };
        // Reject the only exit regardless of which of the six lanes reaches it.
        // Called by both directions of the relay scan.
        const auto reject = [&](int exit, const pnr::CrossbarPath *path)
        {
            ++calls;
            require(exit == (backward ? anchor_node : onward.jump) && path && path->depth == layers,
                    "the relay did not offer its shortest JOINT chain");
            return false;
        };
        const bool accepted = backward
            ? pnr::visitAllBackwardTransit(*tile.cb_type, reverse, nullptr, {-2, 0}, onward.jump,
                                        {}, {}, reject, stopped)
            : pnr::visitAllForwardTransit(*tile.cb_type, {2, 0}, CB_NODE_DST, anchor_node,
                              {}, {}, tile.cb_type->dst_src.get(anchor_node).nodes, reject, stopped);
        require(!accepted && calls == 1 && checks <= check_limit,
                "a rejected exit caused repeated visits in the same Crossbar scan");
    };
    reject_exit(false);
    reject_exit(true);
    // Another branch already requested a deeper STEP. Only this pass can use our exits.
    bool cutoff = true;
    int checks = 0;
    const bool bridged = pnr::visitAllForwardTransit(*tile.cb_type, {2, 0}, CB_NODE_DST, anchor_node,
        {}, {}, {}, [](int, const pnr::CrossbarPath *) { return true; },
        [&] { ++checks; return false; }, pnr::CrossbarTransit::bridged, {}, {1, &cutoff});
    require(!bridged && cutoff && checks <= lanes + 3,
            "a one-level STEP expanded later layers of the six-JOINT bridge");
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    std::vector<int> reached;
    const auto before = tile.cb.joint_busy.nodes;
    // Reject the first driver lane and check the parent's live chain during both visits.
    // Called by the backward Takeoff probe while the relay's visitAllLocalBackward() is active.
    // Each layer occupies a distinct JOINT in the six-level chain.
    const auto trace = pnr::visitBackwardTraceToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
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

} // namespace routing_engines
