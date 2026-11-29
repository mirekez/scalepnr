#include "Mesh.h"

namespace routing_engines
{
namespace
{

// Complete the already-cut owner's GAP before the requester returns.
// Used by case51() to check successful blocking Repair.
void checkRepair()
{
    Mesh m;
    auto requester = connection(m, {3, 3}, {7, 3});
    const auto proposed = m.line({{3, 3}, {4, 3}, {7, 3}});
    const auto owner = occupyJump(m, proposed[1]);
    m.finalize();
    m.router.route_preemption_enabled = true;
    pnr::RouteDesign::BlockingRouteRepair repair(m.router, requester, true);
    require(pnr::RouteDesign::preemptTakeoff(&m.router, proposed[1], requester, true),
            "cannot cut the registered transit owner");
    require(fpga::hasRouteGaps(m.route(owner.task)), "cut did not preserve a route GAP");
    m.store(requester, proposed);
    require(repair.finish(true), "blocking repair did not finish the cut binding");
    expectPath(m.route(requester), proposed);
    expectPath(m.route(owner.task), owner.bypass);
    require(m.router.pending_route_todo.empty(), "repair deferred the cut binding");
    m.audit();
}

// Release a cut owner's complete source tree, then run the ordinary stage failure policy.
// Used by case51() for Basic and Fanouts.
void checkRestart(bool fanouts)
{
    Mesh m;
    auto requester = connection(m, {3, 3}, {7, 3});
    const auto proposed = m.line({{3, 3}, {4, 3}, {7, 3}});
    const auto owner = occupyJump(m, proposed[1]);
    const auto &bypass = owner.bypass[2];
    m.tile(bypass.from).cb_type->dst_src[bypass.local].jump.clearBit(bypass.jump);

    const Coord sibling_tile{0, 4};
    auto &sink = m.cell(sibling_tile, "sibling_sink", {{"I0", false}});
    auto &net = m.net(*owner.task.from, "O", sink, "I0", "transit_owner");
    auto sibling = m.task(net, *owner.task.from, sink);
    auto sibling_path = m.line({owner.task.from->coord, sibling_tile}, output_local, input_local, 6);
    sibling_path.front().shared = true;
    m.store(sibling, sibling_path);
    m.finalize();
    m.router.route_preemption_enabled = true;
    m.router.fanout_stage = fanouts;
    auto &moving = fanouts ? m.router.moving_destination_todo : m.router.moving_deferred_todo;
    {
        pnr::RouteDesign::BlockingRouteRepair repair(m.router, requester, false, &moving);
        require(pnr::RouteDesign::preemptTakeoff(&m.router, proposed[1], requester, true),
                "cannot cut the owner for the restart check");
        m.store(requester, proposed);
        require(repair.finish(true), "an exhausted victim stopped its completed requester");
    }

    require(m.route(owner.task).empty() && m.route(sibling).empty() &&
                m.router.repair_restart_todo.size() == 2 && moving.empty(),
            "Repair did not release and queue the whole source tree in the current stage");
    m.audit();
    m.router.route_todo.push_back(sibling);
    std::vector<Task> moving_source_retries;
    const auto batch = m.router.routeRepairRestarts(fanouts ? "Fanouts routing" : "Basic routing",
                                                   5, false, &moving, moving_source_retries);
    require(!batch.failed && batch.attempted == 2 && batch.completed == 1 &&
                m.router.repair_restart_todo.empty() && m.router.route_todo.empty(),
            "the stage did not consume both fresh tasks exactly once");
    require(moving.size() == 1 && moving.front().to == owner.task.to,
            "only the failed fresh trace should enter the next Moving stage");
    expectPath(m.route(requester), proposed);
    expectPath(m.route(sibling), sibling_path);
    m.audit();
}

} // namespace

// Verify immediate Repair and whole-source restart on exhaustion.
// Used by runRoutingEngineRegression() for 5.1_repair_after_cut.
void case51()
{
    checkRepair();
    checkRestart(false);
    checkRestart(true);
}

} // namespace routing_engines
