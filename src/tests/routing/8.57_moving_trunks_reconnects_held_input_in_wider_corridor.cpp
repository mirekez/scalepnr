#include "Mesh.h"

namespace routing_engines
{

void case857()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord driver{9, 9}, first_arrival{8, 7}, sink{7, 0};
    constexpr Coord sibling{8, 8};
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "routed_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto retained = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, {8, 9}, sibling});
    const auto expected = mesh.line({driver, first_arrival, {1, 7}, {0, 6}, {0, 4}, {0, 2}, sink});
    mesh.finalize();
    mesh.store(retained, trunk);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    const bool connected = traceMovingConnection(router, request, true,
                                                 MovingForwardProbe::before_endpoint_relocation);
    require(connected, "Moving Trunks missed the held input's free wider route");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(retained), trunk);
    mesh.audit();
}
// Reconnect a held input whose free path needs wider bounds after the first JUMP.
// Called by runRoutingEngineRegression() for 8.57_moving_trunks_reconnects_held_input_in_wider_corridor.

} // namespace routing_engines
