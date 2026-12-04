#include "Mesh.h"

namespace routing_engines
{
namespace
{

static void expectConnectedPrefix(const Route &actual, const Route &original, size_t count)
{
    require(actual.size() == count && std::equal(actual.begin(), actual.end(), original.begin(),
        [](const Wire &a, const Wire &b)
        {
            return a.type == b.type && a.from == b.from && a.to == b.to &&
                   a.local == b.local && a.jump == b.jump && a.dst == b.dst;
        }), "the failed connection lost its source-connected prefix or kept a private suffix");
}
// Compare the retained pins and JUMPs up to the expected branching point.
// Called by finishIndependentCuts(), checkRestart() and checkFanoutKeepsTrunk().

static void finishIndependentCuts(size_t stage)
{
    Mesh mesh;
    auto request = connection(mesh, {2, 1}, {5, 1});
    auto blocked = connection(mesh, {1, 3}, {7, 3});
    blocked.net_name = "unreachable_cut";
    auto open = connection(mesh, {1, 5}, {7, 5});
    const auto closed_path = mesh.line({{1, 3}, {2, 3}, {3, 3}, {5, 3}, {7, 3}});
    const auto open_path = mesh.line({{1, 5}, {2, 5}, {3, 5}, {5, 5}, {7, 5}});
    const auto closed_id = mesh.store(blocked, closed_path);
    const auto open_id = mesh.store(open, open_path);
    mesh.store(request, mesh.line({{2, 1}, {5, 1}}));
    mesh.cut(blocked, closed_id, {3, 3}, closed_path[3].jump);
    mesh.cut(open, open_id, {3, 5}, open_path[3].jump);
    mesh.tile({3, 3}).cb_type->dst_src[landing_node].nodes.clearBit(closed_path[3].jump);
    mesh.finalize();
    mesh.router.route_progress_stage = stage;
    // A nested source move must keep the outer stage's Repair failure policy.
    mesh.router.moving_stage = mesh.router.moving_trunks_stage = true;
    const bool moving_fanouts = stage == pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    mesh.router.preserve_routes = moving_fanouts;
    pnr::RouteDesign::BlockingRouteRepair repair(mesh.router, request, true);
    mesh.router.rememberCutRoute(*blocked.net, closed_id);
    mesh.router.rememberCutRoute(*open.net, open_id);
    require(repair.finish(true) && !mesh.router.route_stage_failed,
            "one failed victim stopped the completed requester or the stage");
    require(mesh.router.routeTaskIsComplete(request), "Repair changed the completed requester");
    expectPath(mesh.route(open), open_path);
    const auto &queue = mesh.router.repair_restart_todo;
    require(queue.size() == 1 && pnr::route_detail::sameRouteTask(queue.front(), blocked),
            "only the failed victim should be queued again");
    if (moving_fanouts)
        expectConnectedPrefix(mesh.route(blocked), closed_path, 3);
    else
        require(mesh.route(blocked).empty(), "Moving Trunks did not release the failed trunk");

    mesh.audit();
}
// Check the two Moving stages release the failed cut and finish the other cut in the same Repair.
// Called by case51() for Moving Trunks and Moving Fanouts, with nested Moving flags set.

// Requeue a Moving Fanouts victim whose cut released its entire route.
// Called by case51() to check an empty cut binding.
static void requeueCutWithoutRetainedGap()
{
    Mesh mesh;
    auto requester = connection(mesh, {2, 1}, {5, 1});
    auto victim = connection(mesh, {1, 3}, {7, 3});
    const auto requester_path = mesh.line({{2, 1}, {5, 1}});
    mesh.store(requester, requester_path);
    const size_t binding = mesh.store(victim, mesh.line({{1, 3}, {4, 3}, {7, 3}}));
    mesh.finalize();
    mesh.router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    mesh.router.moving_stage = mesh.router.preserve_routes = true;
    pnr::RouteDesign::BlockingRouteRepair repair(mesh.router, requester, true);
    require(fpga::unrouteNetRoute(*victim.net, binding), "could not release the cut victim");
    mesh.router.rememberCutRoute(*victim.net, binding);
    require(repair.finish(true) && !mesh.router.route_stage_failed,
            "a completely released victim stopped Moving Fanouts");
    const auto &queue = mesh.router.repair_restart_todo;
    require(queue.size() == 1 && pnr::route_detail::sameRouteTask(queue.front(), victim),
            "Moving Fanouts did not requeue the completely released victim");
    expectPath(mesh.route(requester), requester_path);
    mesh.audit();
}

void checkRepair()
{
    Mesh m;
    auto requester = connection(m, {3, 3}, {7, 3});
    const auto proposed = m.line({{3, 3}, {4, 3}, {7, 3}});
    const auto owner = occupyJump(m, proposed[1]);
    Route exact_bypass(owner.original.begin(), owner.original.begin() + 3);
    exact_bypass.push_back(m.jump(owner.original[3].from, owner.original[4].to,
                                  owner.original[3].local, owner.original[4].dst));
    exact_bypass.insert(exact_bypass.end(), owner.original.begin() + 5, owner.original.end());
    m.finalize();
    m.router.route_preemption_enabled = true;
    pnr::RouteDesign::BlockingRouteRepair repair(m.router, requester, true);
    require(pnr::RouteDesign::preemptTakeoff(&m.router, proposed[1], requester, true),
            "cannot cut the registered transit owner");
    require(fpga::hasRouteGaps(m.route(owner.task)), "cut did not preserve a route GAP");
    m.store(requester, proposed);
    require(repair.finish(true), "blocking repair did not finish the cut binding");
    expectPath(m.route(requester), proposed);
    expectPath(m.route(owner.task), exact_bypass);
    require(m.router.pending_route_todo.empty(), "repair deferred the cut binding");
    m.audit();
}
// Complete the already-cut owner's GAP before the requester returns.
// Called by case51() to check successful blocking Repair.

// Exercise the release policy for the active stage after cutting the original trunk.
// Used by case51() for Basic and Fanouts, including a Fanout with no remaining seed.
void checkRestart(bool fanouts, bool sole_trunk = false)
{
    Mesh m;
    auto requester = connection(m, {3, 3}, {7, 3});
    const auto proposed = m.line({{3, 3}, {4, 3}, {7, 3}});
    const auto owner = occupyJump(m, proposed[1]);
    const auto &bypass = owner.bypass[owner.bypass.size() - 4];
    m.tile(bypass.from).cb_type->dst_src[bypass.local].nodes.clearBit(bypass.jump);

    const Coord sibling_tile{0, 4};
    auto &sink = m.cell(sibling_tile, "sibling_sink", {{"I0", false}});
    auto &net = m.net(*owner.task.from, "O", sink, "I0", "transit_owner");
    auto sibling = m.task(net, *owner.task.from, sink);
    auto sibling_path = m.line({owner.task.from->coord, sibling_tile}, output_local, input_local, 6);
    sibling_path.front().shared = true;
    if (sole_trunk)
    {
        sibling.fanout = true;
        m.router.fanout_route_todo.push_back(sibling);
    }
    else
        m.store(sibling, sibling_path);
    m.finalize();
    m.router.route_preemption_enabled = true;
    m.router.fanout_stage = fanouts;
    auto &moving = fanouts ? m.router.moving_destination_todo : m.router.moving_deferred_todo;
    {
        pnr::RouteDesign::BlockingRouteRepair repair(m.router, requester, false);
        require(pnr::RouteDesign::preemptTakeoff(&m.router, proposed[1], requester, true),
                "cannot cut the owner for the restart check");
        m.store(requester, proposed);
        require(repair.finish(true), "an exhausted victim stopped its completed requester");
    }

    if (fanouts)
    {
        expectConnectedPrefix(m.route(owner.task), owner.original, 3);
        if (!sole_trunk)
            expectPath(m.route(sibling), sibling_path);
        const auto &queue = m.router.repair_restart_todo;
        require(queue.size() == 1 && pnr::route_detail::sameRouteTask(queue.front(), owner.task),
                "Fanouts must queue only the cut connection");
        if (!sole_trunk)
        {
            expectPath(m.route(requester), proposed);
            m.audit();
            return;
        }
    }
    else
    {
        require(m.route(owner.task).empty() && !m.router.routeTaskIsComplete(sibling) &&
                    m.router.repair_restart_todo.size() == 2 && moving.empty(),
                "Basic must release and queue the physical output tree");
        m.router.route_todo.push_back(sibling);
    }
    m.audit();
    std::vector<Task> moving_source_retries;
    const auto batch = m.router.routeRepairRestarts(fanouts ? "Fanouts routing" : "Basic routing",
                                                   5, false, &moving, moving_source_retries);
    require(!batch.failed && batch.attempted == (sole_trunk ? 1 : 2) &&
                batch.completed == (sole_trunk ? 0 : 1) &&
                m.router.repair_restart_todo.empty() && m.router.route_todo.empty(),
            "the stage did not consume each fresh task exactly once");
    auto &trunks = m.router.moving_deferred_todo;
    require(trunks.size() == 1 && !trunks.front().fanout && trunks.front().to == owner.task.to,
            "Fanouts hid a failed replacement trunk from the Moving seed queue");
    require(m.router.moving_destination_todo.empty(), "a Generic restart entered the branch queue");
    if (sole_trunk)
    {
        expectConnectedPrefix(m.route(owner.task), owner.original, 3);
        const auto seed_sources = m.router.collectMovingSeedSources(trunks, true);
        require(m.router.fanout_route_todo.size() == 1 && !m.router.routeTaskIsComplete(sibling) &&
                    !m.router.sourceTreeHasCompleteExit(*sibling.from, sibling.from_port) &&
                    m.router.movingSourceSeedPending(seed_sources, m.router.fanout_route_todo.front()),
                "the untouched branch cannot see its queued replacement trunk");
    }
    else
        expectPath(m.route(sibling), sibling_path);
    expectPath(m.route(requester), proposed);
    m.audit();
}
// Check the stage scheduler after the only retained GAP bridge is removed.
// Called by case51() for Basic and Fanouts.

static void checkFanoutKeepsTrunk(size_t stage, bool cut_route, bool already_queued = false,
                                  bool run_moving_retry = false)
{
    Mesh mesh;
    const Coord source{1, 2}, fork{2, 2}, cut{4, 4}, sink{7, 4};
    auto trunk = connection(mesh, source, {7, 2});
    const auto trunk_path = mesh.line({source, fork, {4, 2}, {7, 2}});
    mesh.store(trunk, trunk_path);
    auto &load = mesh.cell(sink, "branch_load", {{"I0", false}});
    mesh.net(*trunk.from, "O", load, "I0", "request");
    auto branch = mesh.task(*trunk.net, *trunk.from, load);
    branch.fanout = true;
    auto path = mesh.line({{3, 4}, cut, {5, 4}, sink});
    path[0] = mesh.jump(fork, {3, 4}, landing_node);
    path[1] = mesh.jump({3, 4}, cut, landing_node);
    path.front().pos = 2;
    path.front().owns_dst = false;
    path.insert(path.begin(), trunk_path.begin(), trunk_path.begin() + 2);
    path[0].shared = path[1].shared = true;
    Task unrelated;
    Route unrelated_path;
    if (run_moving_retry)
    {
        unrelated = connection(mesh, {1, 7}, {8, 7});
        unrelated_path = mesh.line({{1, 7}, {5, 7}, {8, 7}});
    }
    mesh.finalize();
    mesh.router.fanout_stage = true;
    require(mesh.router.routeFanoutTask(branch), "could not route the shared branch before its cut");
    expectPath(mesh.route(branch), path);
    const auto id = branch.net->findRouteBinding(branch.from, branch.to, branch.from_port,
                                                 branch.to_port, branch.net_name).index;
    if (cut_route)
        mesh.cut(branch, id, cut, path[4].jump);
    else
        require(fpga::truncateNetRoute(*branch.net, id, 4), "could not set up a partial fanout");
    mesh.tile(cut).cb_type->dst_src[landing_node].nodes.clearBit(path[4].jump);
    mesh.finalize();
    const bool moving_trunks = stage == pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
    const bool moving_fanouts = stage == pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    mesh.router.fanout_stage = stage == pnr::route_detail::FANOUT_STAGE_INDEX;
    mesh.router.moving_trunks_stage = moving_trunks;
    mesh.router.moving_stage = moving_trunks || moving_fanouts;
    mesh.router.preserve_routes = true;
    mesh.router.route_progress_stage = stage;
    bool completed = false;
    if (already_queued)
    {
        mesh.router.repair_restart_todo.push_back(branch);
        pnr::RouteDesign::BlockingRouteRepair repair(mesh.router, trunk, false);
        mesh.router.rememberCutRoute(*branch.net, id);
        require(repair.finish(true), "the completed requester did not survive the repeated cut");
        require(mesh.router.repair_restart_todo.size() == 1, "a repeated cut queued a duplicate retry");
        require(!fpga::hasRouteGaps(mesh.route(branch)), "a pending retry hid the new cut from Repair");
        completed = mesh.router.routeTaskIsComplete(branch);
    }
    else if (run_moving_retry)
    {
        mesh.router.route_todo = {branch, unrelated};
        const auto batch = mesh.router.routeTaskBatch(pnr::RouteDesign::RouteTaskMode::Moving,
                                                       mesh.router.route_todo, 2, 8, true);
        require(!batch.failed && batch.attempted == 1 && batch.completed == 0,
                "Moving did not yield the batch to its pending Repair restart");
        std::erase_if(mesh.router.route_todo, [](const Task &task) { return task.remove_after_pass; });
        require(mesh.router.route_todo.size() == 1 &&
                    pnr::route_detail::sameRouteTask(mesh.router.route_todo.front(), unrelated),
                "the stale task survived or Moving dispatched the unrelated task before the restart");
        completed = mesh.router.routeTaskIsComplete(branch);
    }
    else if (moving_trunks)
        completed = mesh.router.routeNetTask(branch, 0);
    else if (cut_route)
        completed = mesh.router.repairCutRoute(branch, id, mesh.router.moving_stage);
    else
        completed = mesh.router.routeTaskOrFail(branch, "Fanouts routing", 1, false, false, true);

    require(!completed && !mesh.router.route_stage_failed, "expected a failed GAP without stopping the stage");
    expectPath(mesh.route(trunk), trunk_path);
    if (cut_route)
    {
        const auto &queue = mesh.router.repair_restart_todo;
        require(queue.size() == 1 && queue.front().fanout && pnr::route_detail::sameRouteTask(queue.front(), branch),
                "Repair must preserve the completed trunk and queue just the failed fanout");
    }
    if (cut_route || !mesh.route(branch).empty())
        expectConnectedPrefix(mesh.route(branch), path, 2);
    if (!cut_route)
        require(mesh.router.moving_destination_todo.size() == 1 && mesh.router.repair_restart_todo.empty(),
                "ordinary fanout exhaustion must hand off only the failed branch");
    require(mesh.tile(fork).cb.dst_busy.nodes.testBit(landing_node) &&
            !mesh.tile(fork).cb.src_busy.nodes.testBit(path[2].jump),
            "the branching DST must stay leased and the private SRC must be free");
    mesh.audit();

    if (run_moving_retry)
    {
        mesh.arc(cut, fpga::CB_NODE_DST, landing_node, fpga::CB_NODE_SRC, path[4].jump);
        mesh.finalize();
        std::vector<Task> source_retries;
        const auto retry = mesh.router.routeRepairRestarts(
            "Moving", 8, true, nullptr, source_retries);
        require(!retry.failed && retry.attempted == 1 && retry.completed == 1 &&
                    mesh.router.repair_restart_todo.empty(),
                "the queued fanout did not complete in the same Moving stage");
        expectPath(mesh.route(branch), path);
        expectPath(mesh.route(trunk), trunk_path);
        const auto next = mesh.router.routeTaskBatch(pnr::RouteDesign::RouteTaskMode::Moving,
                                                      mesh.router.route_todo, 1, 8, true);
        require(!next.failed && next.completed == 1 && mesh.router.routeTaskIsComplete(unrelated),
                "the normal Moving queue did not resume after the Repair restart");
        expectPath(mesh.route(unrelated), unrelated_path);
        mesh.audit();
    }
}
// Fail a cut on a branch and check its exact boundary, the trunk and their live leases.
// Called by case51() in Fanouts, Moving Fanouts and Moving Trunks.

// Requeue the same physical source again after a successful route suffers a separate cut.
// Called by case51() to exercise repeated same-stage GAP failure recovery.
void checkSeparateCutsRequeue()
{
    Mesh mesh;
    auto task = connection(mesh, {1, 5}, {9, 5});
    const auto first = mesh.line({{1, 5}, {2, 4}, {3, 4}, {5, 4}, {9, 5}});
    const auto second = mesh.line({{1, 5}, {2, 6}, {3, 6}, {5, 6}, {9, 5}});
    const auto first_binding = mesh.store(task, first);
    mesh.cut(task, first_binding, first[3].from, first[3].jump);
    mesh.tile(first[3].from).cb_type->dst_src[landing_node].nodes.clearBit(first[3].jump);
    mesh.finalize();

    require(!mesh.router.repairCutRoute(task, first_binding, true) &&
                mesh.router.repair_restart_todo.size() == 1,
            "the first failed GAP did not schedule the released net");
    std::vector<Task> deferred;
    const auto rebuilt = mesh.router.routeRepairRestarts("Basic routing", 8, false,
                                                        nullptr, deferred);
    require(!rebuilt.failed && rebuilt.completed == 1 && mesh.router.repair_restart_todo.empty(),
            "ordinary routing did not finish the first requeued net");
    expectPath(mesh.route(task), second);
    mesh.audit();

    const auto binding = task.net->findRouteBinding(task.from, task.to, task.from_port,
                                                     task.to_port, task.net_name).index;
    mesh.cut(task, binding, second[3].from, second[3].jump);
    mesh.tile(second[3].from).cb_type->dst_src[landing_node].nodes.clearBit(second[3].jump);
    mesh.finalize();
    require(!mesh.router.repairCutRoute(task, binding, true) &&
                !mesh.router.route_stage_failed && mesh.route(task).empty() &&
                mesh.router.repair_restart_todo.size() == 1,
            "a separate failed GAP could not requeue the same net in this stage");
    mesh.audit();
}
// Verify that two independent failed cuts can each requeue the same source tree.
// Called by case51().

} // namespace

void case51()
{
    checkRepair();
    finishIndependentCuts(pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX);
    finishIndependentCuts(pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX);
    requeueCutWithoutRetainedGap();
    checkRestart(false);
    checkRestart(true, true);
    checkRestart(true);
    checkFanoutKeepsTrunk(pnr::route_detail::FANOUT_STAGE_INDEX, true);
    checkFanoutKeepsTrunk(pnr::route_detail::FANOUT_STAGE_INDEX, true, true);
    checkFanoutKeepsTrunk(pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX, true);
    checkFanoutKeepsTrunk(pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX, true, false, true);
    checkFanoutKeepsTrunk(pnr::route_detail::FANOUT_STAGE_INDEX, false);
    checkFanoutKeepsTrunk(pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX, true);
    checkFanoutKeepsTrunk(pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX, true, true);
    checkSeparateCutsRequeue();
}
// Check blocking GAP Repair, branch ownership and same-stage requeue after Moving GAP failure.
// Called by runRoutingEngineRegression() for 5.1_repair_after_cut.

} // namespace routing_engines
