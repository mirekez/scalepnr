#include "Mesh.h"

namespace routing_engines
{

namespace
{

// Restart at the output LOCAL when the retained prefix cannot reach its GAP.
// Used by case62() for the out-of-range restart.
void checkAngleGuidedRestart()
{
    Mesh m;
    auto task = connection(m, {0, 3}, {9, 3});
    const auto original = m.line({{0, 3}, {1, 3}, {3, 3}, {7, 3}, {9, 3}});
    const size_t binding = m.store(task, original);
    m.cut(task, binding, {3, 3}, original[3].jump);
    m.tile({3, 3}).cb_type->dst_src[landing_node].jump.clearBit(original[3].jump);
    Route proposed{original.front(),
                   m.jump({0, 3}, {2, 5}, output_local, landing_node, 1, true),
                   m.jump({2, 5}, {5, 5}, landing_node),
                   m.jump({5, 5}, {7, 3}, landing_node)};
    proposed.insert(proposed.end(), original.end() - 3, original.end());
    m.finalize();
    const auto before = work(Engine::repair_fast);
    require(fpga::repairNetRouteGaps(*task.net, binding, {}, 512, 30, {}),
            "source restart did not replace the disconnected prefix");
    require(work(Engine::repair_fast) > before, "source restart never used angle-guided successors");
    expectPath(m.route(task), proposed);
    m.audit();
}

// Finish a source restart with full successors through a two-LOCAL relay.
// Used by case62() for the in-range restart.
void checkFullSearchRestart()
{
    using namespace fpga;
    Mesh m;
    auto task = connection(m, {3, 4}, {8, 4});
    const auto original = m.line({{3, 4}, {4, 4}, {5, 4}, {7, 4}, {8, 4}});
    const size_t binding = m.store(task, original);
    m.cut(task, binding, {5, 4}, original[3].jump);
    m.tile({4, 4}).cb_type->dst_src[landing_node].jump.clearBit(original[2].jump);
    Route proposed{original.front(),
                   m.jump({3, 4}, {5, 6}, output_local, landing_node, 1, true),
                   m.jump({5, 6}, {7, 4}, landing_node)};
    proposed.insert(proposed.end(), original.end() - 3, original.end());
    m.tile({5, 6}).cb_type->dst_src[landing_node].jump.clearBit(proposed[2].jump);
    m.arc({5, 6}, CB_NODE_DST, landing_node, CB_NODE_LOCAL, 307);
    m.arc({5, 6}, CB_NODE_LOCAL, 307, CB_NODE_LOCAL, 308);
    m.arc({5, 6}, CB_NODE_LOCAL, 308, CB_NODE_SRC, proposed[2].jump);
    m.finalize();
    const auto before = work(Engine::repair_full);
    require(fpga::completeNetRouteFromSource(*task.net, binding, {}, 512, 30, {}),
            "full source restart could not cross the longer relay");
    expectPath(m.route(task), proposed);
    require(work(Engine::repair_full) > before, "source restart skipped its full-search window");
    m.audit();
}

// Ground the private input from a completed sibling crossing the sink on its way to another load.
// Used by case62() to exercise a blocked retained DST beside a usable same-source landing.
void checkSiblingLanding()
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
    Route expected(through.begin(), through.begin() + 3);
    mesh.ground(expected, sink, alternate, input_local, joint);
    const size_t binding = mesh.store(task, original);
    const size_t sibling_binding = mesh.store(sibling, through);
    mesh.cut(task, binding, fork, original[2].jump);
    mesh.tile(fork).cb_type->dst_src[landing_node].jump.clearBit(original[2].jump);
    mesh.finalize();

    require(fpga::repairNetRouteGaps(*task.net, binding, {}, 1, 30, {}),
            "the private input did not Ground from its sibling's connected landing");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(sibling), through);
    mesh.audit();
    require(fpga::discardNetBranch(*sibling.net, sibling_binding), "could not remove the donor branch");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}

// Repair a retained GAP only after proving the exact blocked terminal ingress.
// Used by case62() to check a proved Grounding cut and blocking repair.
void checkEndpointPreemption()
{
    Mesh m;
    auto task = connection(m, {2, 3}, {8, 3});
    const auto original = m.line({{2, 3}, {3, 3}, {4, 3}, {7, 3}, {8, 3}});
    const size_t binding = m.store(task, original);
    m.cut(task, binding, {7, 3}, original[4].jump);
    m.tile({7, 3}).cb_type->dst_src[landing_node].jump.clearBit(original[4].jump);
    Route proposed{original[0], original[1], original[2], original[3],
                   m.jump({7, 3}, {6, 4}, landing_node),
                   m.jump({6, 4}, {8, 3}, landing_node, 38, 1)};
    m.ground(proposed, {8, 3}, 38);
    const auto owner = occupyJump(m, proposed[5], true);
    m.finalize();
    m.router.route_preemption_enabled = true;
    require(m.router.repairTaskGaps(task, binding), "Repair did not prove the blocked new Grounding");
    expectPath(m.route(task), proposed);
    expectPath(m.route(owner.task), owner.bypass);
    require(m.router.route_stats.preempt_success == 1 &&
                m.router.pending_route_todo.empty(), "Repair returned before its endpoint cut was repaired");
    m.audit();
}

// Retake a transit jump from an earlier connected fork to the private input's only open entry.
// Used by case62() for a new Grounding and for a jump into the original sink-connected island.
void checkRetainedForkTakeoff(bool retain_island)
{
    Mesh mesh;
    const Coord source{1, 4}, fork{4, 4}, cut_tile{6, 3}, relay{6, 5}, sink{8, 4};
    auto task = connection(mesh, source, sink);
    const Coord island{7, 4};
    const auto old = retain_island
        ? mesh.line({source, fork, {4, 2}, cut_tile, island, sink})
        : mesh.line({source, fork, {4, 2}, cut_tile, sink});
    const size_t binding = mesh.store(task, old);
    mesh.cut(task, binding, cut_tile, old[4].jump);
    mesh.tile(cut_tile).cb_type->dst_src[landing_node].jump.clearBit(old[4].jump);
    Route expected{old[0], old[1], mesh.jump(fork, relay, landing_node, 42, 3),
                   mesh.jump(relay, retain_island ? island : sink, 42, retain_island ? landing_node : 41, 4)};
    if (retain_island)
        expected.insert(expected.end(), old.begin() + 5, old.end());
    else
        mesh.ground(expected, sink, 41);
    const auto transit = occupyJump(mesh, expected[2]);
    mesh.finalize();
    mesh.router.route_preemption_enabled = true;

    require(!mesh.router.repairTaskGaps(task, binding, 256, false, false),
            "Repair cut completed transit with preemption of complete owners disabled");
    expectPath(mesh.route(transit.task), transit.original);
    require(mesh.router.repairCutRoute(task, binding, true),
            "blocking Repair did not use its earlier connected fork");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(transit.task), transit.bypass);
    require(mesh.router.route_stats.preempt_success == 1 && mesh.router.pending_route_todo.empty(),
            "the branch Takeoff must finish its own cut repair");
    mesh.audit();
}

} // namespace

// Exercise source restart, sibling Grounding, and blocking repair of an occupied endpoint.
// Used by runRoutingEngineRegression() for 6.2_finish_source_restart_preemption.
void case62()
{
    checkAngleGuidedRestart();
    checkFullSearchRestart();
    checkSiblingLanding();
    checkEndpointPreemption();
    checkRetainedForkTakeoff(false);
    checkRetainedForkTakeoff(true);
}

} // namespace routing_engines
