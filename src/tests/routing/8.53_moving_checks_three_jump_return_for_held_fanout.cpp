#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case853()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord driver{3, 3}, retained{4, 3}, sibling{5, 3};
    constexpr Coord relay{4, 4}, approach{6, 5}, sink{7, 6};
    constexpr int relay_arrival = 80, bridge = 140, last_approach = 81;
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto stable = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, retained, sibling});

    Route branch{trunk[0], trunk[1],
                 mesh.jump(retained, relay, landing_node, relay_arrival, 1),
                 mesh.jump(relay, approach, bridge, last_approach, 2, true),
                 mesh.jump(approach, sink, last_approach)};
    mesh.arc(relay, CB_NODE_DST, relay_arrival, CB_NODE_LOCAL, bridge);
    mesh.ground(branch, sink, landing_node);
    mesh.finalize();
    mesh.store(stable, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    require(traceMovingConnection(router, request, true, MovingForwardProbe::before_endpoint_relocation),
            "the held input could not reconnect through its sibling");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=nearby_retained_grounding") && event.contains("success=true");
    }), "the nearby retained probe missed a free three-JUMP return");
    expectPath(mesh.route(stable), trunk);
    expectPath(mesh.route(request), branch);
    mesh.audit();
}
// Reconnect a held Fanout through a nearby retained branch and a LOCAL relay.
// Called by runRoutingEngineRegression() for 8.53_moving_checks_three_jump_return_for_held_fanout.

} // namespace routing_engines
