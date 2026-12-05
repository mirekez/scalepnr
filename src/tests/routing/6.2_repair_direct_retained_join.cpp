#include "Mesh.h"

namespace routing_engines
{

static void checkClosedGapStart()
{
    Mesh mesh;
    const Coord source{1, 3}, cut{2, 3}, island{5, 3}, sink{6, 3};
    const auto task = connection(mesh, source, sink);
    const auto original = mesh.line({source, cut, island, sink});
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, original[2].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(original[2].jump);
    mesh.jump({4, 5}, {5, 4}, landing_node);
    mesh.jump({5, 4}, island, landing_node);
    mesh.finalize();

    auto index = mesh.router.backwardDockingIndex(island, fpga::FULL_SEARCH_RADIUS);
    const fpga::RepairIncomingSources incoming = [&](Coord at, fpga::CBNodeNameType kind,
        int node, const fpga::RepairIncomingSourceVisitor &visit)
    { pnr::visitBackwardPhysicalSources(index, at, kind, node, visit); };
    // Follow physical predecessors when the retained GAP requests reverse search.
    // Called by RouteRepair's boundary check and nearby reverse join.
    const auto retained = mesh.route(task);
    const auto before = work(Engine::repair_full);
    require(!fpga::repairNetRouteGaps(*task.net, binding, {}, 128, 20, {}, {}, incoming),
            "Repair found a bridge from a closed GAP start");
    const auto expanded = work(Engine::repair_full) - before;
    require(expanded == 1, "a closed GAP start expanded " + std::to_string(expanded) +
                              " states through an unrelated reverse frontier");
    expectTrimmedGap(mesh.route(task), retained);
    mesh.audit();
}
// Refuse reverse search when its exact forward anchor has no eligible departure.
// Called by case62DirectRetainedJoin().

static void checkForwardGapWithMarkedJoint()
{
    Mesh mesh;
    const Coord source{1, 3}, cut{2, 3}, approach{3, 4}, island{5, 3}, sink{6, 3};
    const auto task = connection(mesh, source, sink);
    auto original = mesh.line({source, cut, island, sink});
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, original[2].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(original[2].jump);

    constexpr int joint = 11;
    mesh.tile(island).cb_type->dst_src[landing_node].nodes.clearBit(original[3].jump);
    mesh.arc(island, fpga::CB_NODE_DST, landing_node, fpga::CB_NODE_JOINT, joint);
    mesh.arc(island, fpga::CB_NODE_JOINT, joint, fpga::CB_NODE_SRC, original[3].jump);
    original[3].joint = joint;
    const auto first = mesh.jump(cut, approach, landing_node);
    const auto second = mesh.jump(approach, island, landing_node);
    mesh.finalize();

    auto &marked = mesh.tile(island).cb.joint_dst_deadend.nodes;
    marked.setBit(joint);
    require(fpga::repairNetRouteGaps(*task.net, binding, {}, 128, 20),
            "a reverse Grounding mark hid the free forward join to a retained SRC");
    original.insert(original.begin() + 2, first);
    original[3] = second;
    expectPath(mesh.route(task), original);
    require(mesh.tile(island).cb.joint_busy.nodes.testBit(joint),
            "the repaired route did not lease the free JOINT");
    require(marked.testBit(joint), "forward GAP Repair erased a reverse Grounding mark");
    mesh.audit();
}
// Rejoin a retained SRC through a free JOINT with a persistent reverse Grounding mark.
// Called by case62DirectRetainedJoin().

// Rejoin the exact retained DST through a free landing one jump short of the island.
// Used by runRoutingEngineRegression() for 6.2_repair_direct_retained_join.
// Each distractor needs its own physical SRC mapping, landing DST and lease check.
void case62DirectRetainedJoin()
{
    Mesh m;
    const fpga::Coord source{4, 2}, cut{5, 2}, tail{3, 4}, sink{5, 6};
    const fpga::Coord approach{4, 4}, detour{3, 3};
    auto task = connection(m, source, sink);
    const auto original = m.line({source, cut, tail, sink});
    const size_t binding = m.store(task, original);
    m.cut(task, binding, cut, original[2].jump);
    m.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(original[2].jump);

    for (int lane = 0; lane < 12; ++lane)
        m.jump(approach, detour, landing_node, 40 + lane, lane);

    Route proposed{original[0], original[1],
                   m.jump(cut, approach, landing_node),
                   m.jump(approach, tail, landing_node, original[2].dst)};
    proposed.insert(proposed.end(), original.begin() + 3, original.end());
    m.finalize();
    const auto expanded = work(Engine::repair_full);
    require(fpga::repairNetRouteGaps(*task.net, binding, {}, 128, 20, {}),
            "Repair missed the free jump to its retained exit");
    expectPath(m.route(task), proposed);
    m.audit();
    require(work(Engine::repair_full) - expanded < 12,
            "Repair explored the unrelated exits before its direct join");
    checkClosedGapStart();
    checkForwardGapWithMarkedJoint();
}

} // namespace routing_engines
