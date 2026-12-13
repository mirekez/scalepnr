#include "Mesh.h"
#include "MovingLimits.h"

#include <algorithm>

namespace routing_engines
{

static void checkThreeJumpReturn(bool remote_branch)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(26, 12);
    constexpr Coord driver{3, 3}, retained{4, 3};
    const Coord sibling = remote_branch ? Coord{21, 3} : Coord{5, 3};
    const Coord relay = remote_branch ? Coord{10, 4} : Coord{4, 4};
    const Coord approach = remote_branch ? Coord{16, 5} : Coord{6, 5};
    const Coord sink = remote_branch ? Coord{22, 6} : Coord{7, 6};
    constexpr int relay_arrival = 80, bridge = 140, last_approach = 81;
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto stable = mesh.task(*request.net, *request.from, other);
    const auto trunk = remote_branch ? mesh.line({driver, retained, {10, 2}, {16, 2}, sibling})
                                     : mesh.line({driver, retained, sibling});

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
    require(tracePlacedMovingFixture(router, request, true, MovingForwardProbe::before_endpoint_relocation),
            "the held input could not reconnect through its sibling");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=nearby_retained_grounding") && event.contains("success=true");
    }), "the short retained probe missed a free three-JUMP return");
    expectPath(mesh.route(stable), trunk);
    expectPath(mesh.route(request), branch);
    mesh.audit();
}
// Reconnect a held Fanout through a LOCAL relay from a nearby or remote retained branch.
// Called by case853().

void case853()
{
    checkThreeJumpReturn(false);
    checkThreeJumpReturn(true);
}
// Confirm that a short route can start at a distant retained branch when nearer branches also exist.
// Called by runRoutingEngineRegression() for 8.53_moving_checks_three_jump_return_for_held_fanout.

} // namespace routing_engines
