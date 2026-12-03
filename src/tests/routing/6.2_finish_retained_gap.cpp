#include "Mesh.h"

namespace routing_engines
{

namespace
{

// Leave the cut route unchanged when only an alternate output LOCAL path reaches its island.
// Called by case62() to distinguish GAP Repair from a fresh route of the net.
void checkGapDoesNotRestartAtDriver()
{
    Mesh m;
    auto task = connection(m, {0, 3}, {9, 3});
    const auto original = m.line({{0, 3}, {1, 3}, {3, 3}, {7, 3}, {9, 3}});
    const size_t binding = m.store(task, original);
    m.cut(task, binding, {3, 3}, original[3].jump);
    m.tile({3, 3}).cb_type->dst_src[landing_node].nodes.clearBit(original[3].jump);
    m.jump({0, 3}, {2, 5}, output_local, landing_node, 1, true);
    m.jump({2, 5}, {5, 5}, landing_node);
    m.jump({5, 5}, {7, 3}, landing_node);
    m.finalize();
    const Route cut_route = m.route(task);
    require(!fpga::repairNetRouteGaps(*task.net, binding, {}, 512, 30, {}),
            "GAP Repair replaced the retained prefix from the output LOCAL");
    require(fpga::hasRouteGaps(m.route(task)), "the original GAP was removed");
    expectTrimmedGap(m.route(task), cut_route);
    m.audit();
}

// Keep a completed sibling's separate connected path outside the retained GAP.
// Called by case62() to verify that a same-source landing still needs a path from the GAP start.
void checkSiblingLandingOutsideGap()
{
    Mesh mesh;
    const Coord source{1, 3}, sink{7, 3}, peer{8, 6}, fork{4, 3};
    auto task = connection(mesh, source, sink);
    auto &load = mesh.cell(peer, "sibling", {{"I0", false}});
    mesh.net(*task.from, "O", load, "I0", "request");
    auto sibling = mesh.task(*task.net, *task.from, load);
    const auto original = mesh.line({source, fork, {5, 3}, sink});
    constexpr int alternate = 46, joint = 57;
    Route through{mesh.pin(source, output_local, true),
                  mesh.jump(source, {4, 6}, output_local, landing_node, 1, true),
                  mesh.jump({4, 6}, sink, landing_node, alternate),
                  mesh.jump(sink, peer, alternate)};
    mesh.ground(through, peer, landing_node);
    Route terminal;
    mesh.ground(terminal, sink, alternate, input_local, joint);
    const size_t binding = mesh.store(task, original);
    const size_t sibling_binding = mesh.store(sibling, through);
    mesh.cut(task, binding, fork, original[2].jump);
    mesh.tile(fork).cb_type->dst_src[landing_node].nodes.clearBit(original[2].jump);
    mesh.finalize();

    const Route cut_route = mesh.route(task);
    require(!fpga::repairNetRouteGaps(*task.net, binding, {}, 256, 30),
            "GAP Repair used a sibling path disconnected from the retained start");
    require(fpga::hasRouteGaps(mesh.route(task)), "the private input lost its GAP");
    expectTrimmedGap(mesh.route(task), cut_route);
    expectPath(mesh.route(sibling), through);
    mesh.audit();
    require(fpga::discardNetBranch(*sibling.net, sibling_binding), "could not remove the donor branch");
    expectTrimmedGap(mesh.route(task), cut_route);
    mesh.audit();
}

// Repair the exact GAP through a free bypass while preserving its retained fragments.
// Called by case62() for the foreign SRC rejection and the free positive control.
void checkExactGapBypass()
{
    Mesh mesh;
    auto task = connection(mesh, {2, 3}, {8, 3});
    const auto original = mesh.line({{2, 3}, {3, 3}, {4, 3}, {7, 3}, {8, 3}});
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, {7, 3}, original[4].jump);
    mesh.tile({7, 3}).cb_type->dst_src[landing_node].nodes.clearBit(original[4].jump);

    constexpr int bypass_joint = 44;
    Route bypass{original[0], original[1], original[2], original[3],
                 mesh.jump({7, 3}, {6, 4}, landing_node),
                 mesh.jump({6, 4}, {8, 3}, landing_node, original[4].dst,
                           1, false, bypass_joint)};
    bypass.insert(bypass.end(), original.end() - 2, original.end());
    const auto owner = occupyJump(mesh, bypass[4]);
    mesh.finalize();

    const Route cut_route = mesh.route(task);
    require(!fpga::repairNetRouteGaps(*task.net, binding, {}, 256, 30),
            "GAP Repair used the foreign owner's departure");
    require(fpga::hasRouteGaps(mesh.route(task)), "the occupied bypass removed the GAP");
    expectTrimmedGap(mesh.route(task), cut_route);
    expectPath(mesh.route(owner.task), owner.original);
    mesh.audit();

    require(fpga::discardNetBranch(*owner.task.net, owner.binding),
            "could not release the bypass owner");
    require(mesh.router.repairTaskGaps(task, binding, 256),
            "the free bypass could not join the exact GAP boundaries");
    expectPath(mesh.route(task), bypass);
    require(std::ranges::any_of(mesh.route(task), [&](const auto &wire)
            { return wire.jump == bypass[5].jump && wire.joint == bypass_joint; }),
            "the repaired bypass omitted its Crossbar JOINT");
    mesh.audit();
}

// Preserve the retained prefix when the only free bypass departs before the GAP.
// Called by case62() for a retained input and a retained downstream island.
void checkGapDoesNotRewindPrefix(bool retain_island)
{
    Mesh mesh;
    const Coord source{1, 4}, fork{4, 4}, cut_tile{6, 3}, relay{6, 5}, sink{8, 4};
    const Coord island{7, 4};
    auto task = connection(mesh, source, sink);
    const auto old = retain_island
        ? mesh.line({source, fork, {4, 2}, cut_tile, island, sink})
        : mesh.line({source, fork, {4, 2}, cut_tile, sink});
    const size_t binding = mesh.store(task, old);
    mesh.cut(task, binding, cut_tile, old[4].jump);
    mesh.tile(cut_tile).cb_type->dst_src[landing_node].nodes.clearBit(old[4].jump);
    mesh.jump(fork, relay, landing_node, 42, 3);
    mesh.jump(relay, retain_island ? island : sink, 42,
              retain_island ? landing_node : 41, 4);
    if (!retain_island)
    {
        Route terminal;
        mesh.ground(terminal, sink, 41);
    }
    mesh.finalize();

    const Route cut_route = mesh.route(task);
    require(!fpga::repairNetRouteGaps(*task.net, binding, {}, 256, 30),
            "GAP Repair replaced the retained path before the gap's start");
    require(fpga::hasRouteGaps(mesh.route(task)), "the retained boundary lost its GAP");
    expectTrimmedGap(mesh.route(task), cut_route);
    mesh.audit();
}

void checkRepairSkipsOldIslandVisit()
{
    Mesh mesh;
    const Coord source{1, 4}, cut{3, 4}, relay{5, 5}, island{7, 4}, sink{9, 4};
    constexpr int takeoff_joint = 44;
    auto task = connection(mesh, source, sink);
    auto original = mesh.line({source, cut, island, sink});
    mesh.tile(source).cb_type->local_src[output_local].nodes.clearBit(original[1].jump);
    original[1] = mesh.jump(source, cut, output_local, landing_node, 0, true, takeoff_joint);
    mesh.finalize();
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, original[2].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(original[2].jump);
    mesh.finalize();

    const Route before = mesh.route(task);
    require(!fpga::repairNetRouteGaps(*task.net, binding, {}, 512, 30),
            "Repair joined an island with no available upstream route");
    expectTrimmedGap(mesh.route(task), before);
    require(mesh.tile(source).cb.joint_busy.nodes.testBit(takeoff_joint) &&
                mesh.tile(source).cb.src_busy.nodes.testBit(original[1].jump),
            "Trimming the GAP released the retained Takeoff lease");
    require(!mesh.tile(cut).cb.dst_busy.nodes.testBit(landing_node) &&
                !mesh.tile(island).cb.dst_busy.nodes.testBit(landing_node) &&
                !mesh.tile(island).cb.src_busy.nodes.testBit(original[3].jump),
            "Repair left a lease on either old boundary visit");
    mesh.audit();

    constexpr int alternate = 45;
    Route expected{original[0], original[1],
                   mesh.jump(cut, relay, landing_node, alternate, 1),
                   mesh.jump(relay, sink, alternate, landing_node, 1)};
    expected.insert(expected.end(), original.end() - 2, original.end());
    mesh.finalize();

    require(fpga::repairNetRouteGaps(*task.net, binding, {}, 512, 30),
            "Repair could not bypass the original sink-side visit");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Keep the retained Takeoff leased while Repair removes and bypasses the old boundary visits.
// Called by case62() for the failed Repair and the free bypass.

} // namespace

// Exercise retained GAP boundaries, sibling ownership, and a free typed bypass.
// Used by runRoutingEngineRegression() for 6.2_finish_retained_gap.
void case62()
{
    checkRepairSkipsOldIslandVisit();
    checkGapDoesNotRestartAtDriver();
    checkSiblingLandingOutsideGap();
    checkExactGapBypass();
    checkGapDoesNotRewindPrefix(false);
    checkGapDoesNotRewindPrefix(true);
}

} // namespace routing_engines
