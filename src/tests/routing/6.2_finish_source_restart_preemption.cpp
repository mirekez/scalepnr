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

// Reach an occupied inter-Tile Takeoff through a free continuation of the fork's Crossbar wire.
// Used by case62() to reproduce the alternate ingress for Example 1 input 29548/I1.
void checkContinuedForkTakeoff()
{
    Mesh mesh;
    const Coord source{1, 4}, fork{4, 4}, cut{6, 3}, sink{6, 5};
    auto task = connection(mesh, source, sink);
    Route original{mesh.pin(source, output_local, true),
                   mesh.jump(source, fork, output_local, 19, 0, true),
                   mesh.jump(fork, cut, 19),
                   mesh.jump(cut, sink, landing_node, 41)};
    mesh.ground(original, sink, 41, input_local, 8);
    const size_t binding = mesh.store(task, original);
    mesh.cut(task, binding, cut, original[3].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].jump.clearBit(original[3].jump);

    auto local = mesh.jump(fork, fork, 19, 2, 1);
    auto crossing = mesh.jump(fork, sink, 2, 32, 3);
    Route expected{original[0], original[1], local, crossing};
    mesh.ground(expected, sink, 32, input_local, 8);
    auto transit = occupyJump(mesh, crossing);
    mesh.finalize();
    mesh.router.route_preemption_enabled = true;
    // Block only the internal continuation while the branch and transit stay live.
    mesh.tile(fork).cb.src_busy.jump.setBit(local.jump);
    require(!mesh.router.repairTaskGaps(task, binding, 256),
            "Repair bypassed a lease on the intra-Tile continuation");
    mesh.tile(fork).cb.src_busy.jump.clearBit(local.jump);
    expectPath(mesh.route(transit.task), transit.original);
    require(!mesh.router.repairTaskGaps(task, binding, 256, false, false),
            "intra-Tile continuity bypassed the completed-victim policy");
    expectPath(mesh.route(transit.task), transit.original);
    require(mesh.router.repairCutRoute(task, binding, true),
            "a free intra-Tile continuation could not reach the branch Takeoff");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(transit.task), transit.bypass);
    require(mesh.router.route_stats.preempt_success == 1 && mesh.router.pending_route_todo.empty(),
            "the continued Takeoff did not finish its displaced transit");
    mesh.audit();
}

// Check whether the first occupied Takeoff leaves any shared allowance for the second.
// Used by case62() for under-allowance and exhausting dead ends.
// Each arc in the dead end joins a different pair of physical JOINTs.
void checkCompetingDriverTakeoffs(bool exhausts_allowance)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{3, 4}, cut{3, 2}, landing{4, 4}, sink{7, 4};
    auto task = connection(mesh, source, sink);
    const Route old = mesh.line({source, cut, {6, 2}, sink});
    const size_t binding = mesh.store(task, old);
    mesh.cut(task, binding, cut, old[2].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].jump.clearBit(old[2].jump);

    const Wire first = mesh.jump(source, landing, output_local, 46, 2, true);
    const Wire second = mesh.jump(source, landing, output_local, 47, 3, true);
    const Coord other_source{0, 7}, other_sink{8, 8};
    auto &driver = mesh.cell(other_source, "first_owner_driver", {{"O", true}});
    auto &load = mesh.cell(other_sink, "first_owner_sink", {{"I0", false}});
    auto &net = mesh.net(driver, "O", load, "I0", "first_owner");
    auto first_owner = mesh.task(net, driver, load);
    Route transit{mesh.pin(other_source, output_local, true),
                  mesh.jump(other_source, {1, 7}, output_local, 74, 6, true),
                  mesh.jump({1, 7}, source, 74, 75, 6),
                  mesh.jump(source, landing, 75, first.dst, 2),
                  mesh.jump(landing, other_sink, first.dst, 76, 6)};
    mesh.ground(transit, other_sink, 76);
    mesh.store(first_owner, transit);
    const auto second_owner = occupyJump(mesh, second);
    mesh.arc(landing, CB_NODE_DST, first.dst, CB_NODE_JOINT, 600);
    const int dead_end_edges = exhausts_allowance ? 350 : 120;
    for (int joint = 600; joint < 600 + dead_end_edges; ++joint)
        mesh.arc(landing, CB_NODE_JOINT, joint, CB_NODE_JOINT, joint + 1);
    Route expected{old.front(), second, mesh.jump(landing, sink, second.dst, 48, 4)};
    mesh.ground(expected, sink, 48);
    mesh.finalize();
    mesh.router.route_preemption_enabled = true;
    const Route cut_route = mesh.route(task);
    const bool repaired = mesh.router.repairTaskGaps(task, binding, 192, true);
    if (exhausts_allowance)
    {
        require(!repaired, "a later Takeoff received states after the shared allowance was exhausted");
        expectPath(mesh.route(task), cut_route);
        expectPath(mesh.route(second_owner.task), second_owner.original);
    }
    else
    {
        require(repaired, "the second occupied Takeoff did not use the remaining shared allowance");
        expectPath(mesh.route(task), expected);
        expectPath(mesh.route(second_owner.task), second_owner.bypass);
    }
    expectPath(mesh.route(first_owner), transit);
    mesh.audit();
}

// Reuse the cut input's two terminal JOINTs from a different live DST in its own Tile.
// Used by case62() for the six-JOINT Grounding of Example 1 input 29548/I1.
// Each adjacent pair describes a distinct directed Crossbar arc in the captured chain.
void checkPrivateGroundingJoints()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{1, 4}, sink{6, 4}, cut{7, 5}, relay{8, 4};
    auto task = connection(mesh, source, sink);
    Route old{mesh.pin(source, output_local, true),
              mesh.jump(source, sink, output_local, 35, 1, true),
              mesh.jump(sink, cut, 35), mesh.jump(cut, relay, landing_node),
              mesh.jump(relay, sink, landing_node, 41)};
    mesh.ground(old, sink, 41, input_local, 8);
    auto &terminal = old[old.size() - 2];
    terminal.joint2 = 22;
    auto &type = *mesh.tile(sink).cb_type;
    type.dst_joint[41].joint.clearBit(8);
    mesh.arc(sink, CB_NODE_DST, 41, CB_NODE_JOINT, 22);
    mesh.arc(sink, CB_NODE_JOINT, 22, CB_NODE_JOINT, 8);
    const size_t binding = mesh.store(task, old);
    mesh.cut(task, binding, cut, old[3].jump);
    mesh.tile(cut).cb_type->dst_src[landing_node].jump.clearBit(old[3].jump);
    const std::array chain{60, 45, 64, 49, 22, 8};
    mesh.arc(sink, CB_NODE_DST, 35, CB_NODE_JOINT, chain.front());
    for (size_t i = 1; i < chain.size(); ++i)
        mesh.arc(sink, CB_NODE_JOINT, chain[i - 1], CB_NODE_JOINT, chain[i]);
    const Coord decoy{6, 3};
    mesh.jump(sink, decoy, 35, 75);
    mesh.arc(decoy, CB_NODE_DST, 75, CB_NODE_JOINT, 600);
    for (int id = 600; id < 900; ++id)
        mesh.arc(decoy, CB_NODE_JOINT, id, CB_NODE_JOINT, id + 1);
    const Coord other_source{3, 6}, other_sink{8, 6};
    auto &driver = mesh.cell(other_source, "other_driver", {{"O", true}});
    auto &load = mesh.cell(other_sink, "other_load", {{"I0", false}});
    auto &signal = mesh.net(driver, "O", load, "I0", "other_net");
    auto other = mesh.task(signal, driver, load);
    Route transit{mesh.pin(other_source, output_local, true),
                  mesh.jump(other_source, sink, output_local, 52, 7, true),
                  mesh.jump(sink, other_sink, 52, 53, 7, false, 49)};
    mesh.ground(transit, other_sink, 53);
    const size_t other_binding = mesh.store(other, transit);
    mesh.finalize();
    require(!mesh.router.repairTaskGaps(task, binding, 192), "Repair used a foreign JOINT");
    expectPath(mesh.route(other), transit);
    mesh.audit();
    require(discardNetBranch(signal, other_binding), "could not free the intermediate JOINT");
    require(mesh.router.repairTaskGaps(task, binding, 192),
            "an earlier DST could not rejoin the private terminal JOINT chain");
    const auto &repaired = mesh.route(task);
    require(repaired.size() == chain.size() + 4 &&
            repaired[1].jump == old[1].jump && repaired.back().local == input_local,
            "the physical prefix or input pin changed");
    for (size_t i = 0; i < chain.size(); ++i)
        require(repaired[i + 2].type == Wire::WIRE_ROUTE_EDGE &&
                repaired[i + 2].to_node_type == CB_NODE_JOINT && repaired[i + 2].to_node == chain[i],
                "Grounding omitted a physical JOINT");
    mesh.audit();
}

} // namespace

// Exercise source restart, shared Takeoff allowance, sibling Grounding, and blocking endpoint Repair.
// Used by runRoutingEngineRegression() for 6.2_finish_source_restart_preemption.
void case62()
{
    checkAngleGuidedRestart();
    checkFullSearchRestart();
    checkSiblingLanding();
    checkEndpointPreemption();
    checkRetainedForkTakeoff(false);
    checkRetainedForkTakeoff(true);
    checkPrivateGroundingJoints();
    checkContinuedForkTakeoff();
    checkCompetingDriverTakeoffs(false);
    checkCompetingDriverTakeoffs(true);
}

} // namespace routing_engines
