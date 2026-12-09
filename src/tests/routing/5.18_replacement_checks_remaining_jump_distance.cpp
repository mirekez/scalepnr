#include "Mesh.h"
#include "RouteReplacementBudget.h"

namespace routing_engines
{

void case518()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord driver{7, 8}, branch{8, 8}, first_landing{8, 6}, sink{8, 0};
    constexpr Coord requester{7, 6};
    auto victim = connection(mesh, driver, sink);
    auto request = connection(mesh, requester, first_landing);
    const auto original = mesh.line({driver, branch, first_landing, {8, 4}, {8, 2}, sink});
    auto replacement = mesh.line({driver, branch, {9, 6}, {9, 4}, {9, 2}, sink}, output_local, input_local, 1);
    replacement[1] = original[1];
    const auto requested = mesh.line({requester, first_landing});

    constexpr int first_lane = 100, lanes = 12;
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(branch, {8, 7}, landing_node, first_lane + lane, lane);
        for (int y = 7; y > 1; --y)
        {
            const auto edge = mesh.jump({8, y}, {8, y - 1}, first_lane, first_lane + lane, lane);
            for (int arrival = 1; arrival < lanes; ++arrival)
                mesh.arc({8, y}, CB_NODE_DST, first_lane + arrival, CB_NODE_SRC, edge.jump);
        }
    }
    for (int joint = 210; joint < 660; ++joint)
        mesh.arc(sink, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);

    mesh.finalize();
    mesh.store(victim, original);
    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.backwardResolveIndex(sink, 10);
    require(router.docking_resolved_arcs.maximum_jump_span.y == 2,
            "the fixture must have two Tiles as the maximum vertical JUMP");
    const RouteReplacementBudget budget(256);
    const std::vector<RouteCutNode> cuts{{first_landing, CB_NODE_DST, landing_node}};
    require(router.replacePreemptedRoutes(request, cuts, requested),
            "short departures spent the replacement work on impossible remaining distance");
    mesh.store(request, requested);
    expectPath(mesh.route(victim), replacement);
    expectPath(mesh.route(request), requested);
    mesh.audit();
}
// Keep a replacement with four two-Tile JUMPs eligible among shorter departures.
// Called by runRoutingEngineRegression() for 5.18_replacement_checks_remaining_jump_distance.
// The decoy paths use distinct physical JUMPs and cannot be built as one bit mask.

} // namespace routing_engines
