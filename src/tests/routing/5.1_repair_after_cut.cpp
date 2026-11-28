#include "Mesh.h"

namespace routing_engines
{

// Complete the already-cut owner's GAP before the requester returns.
// Used by 5.1_repair_after_cut.
void case51()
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

} // namespace routing_engines
