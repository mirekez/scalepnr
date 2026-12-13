#include "Mesh.h"
#include "MovingLimits.h"

#include <algorithm>

namespace routing_engines
{

void case858()
{
    using namespace pnr::route_detail;
    Mesh mesh(16, 10);
    constexpr Coord driver{10, 5}, retained{7, 5}, turn{1, 5}, approach{3, 6}, sink{8, 6};
    constexpr int retained_dst = 80, turn_dst = 81, approach_dst = 82;
    auto request = connection(mesh, driver, sink);
    const Route prefix{mesh.pin(driver, output_local, true),
                       mesh.jump(driver, retained, output_local, retained_dst, 0, true)};
    Route expected{prefix[0], prefix[1],
                   mesh.jump(retained, turn, retained_dst, turn_dst),
                   mesh.jump(turn, approach, turn_dst, approach_dst),
                   mesh.jump(approach, sink, approach_dst)};
    mesh.ground(expected, sink, landing_node);
    mesh.finalize();
    mesh.store(request, prefix);
    // This prefix keeps the last arrival leased while the enclosing move holds the sink.
    mesh.tile(retained).cb.dst_busy.nodes.setBit(retained_dst);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    const auto before = work(Engine::backward_join);
    require(tracePlacedMovingFixture(router, request, true, MovingForwardProbe::before_endpoint_relocation),
            "the held trunk could not close from its retained prefix");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=nearby_retained_grounding") &&
               event.contains("wider_retry=true success=true");
    }), "the nearby Grounding probe missed the held trunk's three-JUMP return");
    require(work(Engine::backward_join) - before <= full_search_states_per_hop,
            "the two widths exceeded the shared Grounding allowance");
    expectPath(mesh.route(request), expected);
    require(request.from->coord == driver && request.to->coord == sink,
            "a held endpoint moved during the placed route check");
    require(router.pending_route_todo.empty(), "Moving deferred the held trunk");
    mesh.audit();
}
// Rejoin a held input trunk through a three-JUMP return after a wider landing is seen.
// Called by runRoutingEngineRegression() for 8.58_moving_checks_three_jump_return_for_held_trunk.

} // namespace routing_engines
