#include "Mesh.h"

namespace routing_engines
{

void case772()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord driver{9, 0}, anchor{9, 1}, sibling{9, 2}, sink{7, 4};
    constexpr Coord west{4, 1}, turn{1, 2}, beyond{0, 3}, ingress{6, 3};

    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "completed_sink", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, anchor, sibling});
    Route expected{trunk[0], trunk[1], mesh.jump(anchor, west, landing_node),
                   mesh.jump(west, turn, landing_node),
                   mesh.jump(turn, beyond, landing_node),
                   mesh.jump(beyond, ingress, landing_node),
                   mesh.jump(ingress, sink, landing_node)};
    mesh.ground(expected, sink, landing_node);
    mesh.finalize();
    mesh.store(trunk_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    require(traceMovingConnection(router, request, true,
                    MovingForwardProbe::before_endpoint_relocation),
            "the wider Grounding pass missed the free retained branch");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(trunk_task), trunk);
    require(router.route_stats.preempt_success == 0,
            "the free retained branch displaced an existing owner");
    mesh.audit();
}
// Connect a retained branch through the only free wider Grounding path.
// Called by runRoutingEngineRegression() for the retained five-JUMP regression.

} // namespace routing_engines
