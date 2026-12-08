#include "Mesh.h"

namespace routing_engines
{

namespace
{

void checkWiderRetainedReturn(Coord sink, std::initializer_list<Coord> suffix)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord driver{9, 0}, anchor{9, 1}, sibling{9, 2};

    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "completed_sink", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, anchor, sibling});
    Route expected{trunk[0], trunk[1]};
    Coord from = anchor;
    for (const Coord to : suffix)
    {
        expected.push_back(mesh.jump(from, to, landing_node));
        from = to;
    }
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
// Called by case776() for five- and six-JUMP returns from a nearby branch.
// Each consecutive pair of Crossbars needs its own physical JUMP.

} // namespace

void case776()
{
    checkWiderRetainedReturn({7, 4}, {{4, 1}, {1, 2}, {0, 3}, {6, 3}, {7, 4}});
    checkWiderRetainedReturn({7, 4}, {{4, 1}, {2, 2}, {1, 2}, {0, 3}, {6, 3}, {7, 4}});
}
// Exercise five- and six-JUMP returns through seven-Tile overshoot.
// Called by runRoutingEngineRegression() for 7.76_moving_grounds_retained_branch_through_wider_detour.

} // namespace routing_engines
