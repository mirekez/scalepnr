#include "Mesh.h"
#include "RouteReplacementBudget.h"

namespace routing_engines
{

static void addShortLanes(Mesh &mesh, Coord branch)
{
    using namespace fpga;
    constexpr int first_lane = 100, lanes = 12;
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(branch, {8, 7}, anchor_node, first_lane + lane, lane);
        for (int y = 7; y > 1; --y)
        {
            const auto edge = mesh.jump({8, y}, {8, y - 1}, first_lane, first_lane + lane, lane);
            for (int arrival = 1; arrival < lanes; ++arrival)
                mesh.arc({8, y}, CB_NODE_DST, first_lane + arrival, CB_NODE_SRC, edge.jump);
        }
    }
}
// Connect twelve short vertical lanes that cannot finish at the requested input.
// Called by checkRemainingDistance() and checkBlockedArrival().
// Each lane requires distinct physical JUMPs and directed arcs to all subsequent lanes.

static void checkRemainingDistance()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord driver{7, 8}, branch{8, 8}, first_anchor{8, 6}, sink{8, 0};
    constexpr Coord requester{7, 6};
    auto victim = connection(mesh, driver, sink);
    auto request = connection(mesh, requester, first_anchor);
    const auto original = mesh.line({driver, branch, first_anchor, {8, 4}, {8, 2}, sink});
    auto replacement = mesh.line({driver, branch, {9, 6}, {9, 4}, {9, 2}, sink}, output_local, input_local, 1);
    replacement[1] = original[1];
    const auto requested = mesh.line({requester, first_anchor});

    addShortLanes(mesh, branch);
    for (int joint = 210; joint < 660; ++joint)
        mesh.arc(sink, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);

    mesh.finalize();
    mesh.store(victim, original);
    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    require(mesh.device.maximum_jump_span.y == 2,
            "the fixture must have two Tiles as the maximum vertical JUMP");
    const RouteReplacementBudget budget(256);
    const std::vector<RouteCutNode> cuts{{first_anchor, CB_NODE_DST, anchor_node}};
    require(router.replacePreemptedRoutes(request, cuts, requested),
            "short departures spent the replacement work on impossible remaining distance");
    mesh.store(request, requested);
    expectPath(mesh.route(victim), replacement);
    expectPath(mesh.route(request), requested);
    mesh.audit();
}
// Keep a replacement with four two-Tile JUMPs eligible among shorter departures.
// Called by case518() for the reachable control.
// The fixture needs each physical JOINT to be a separate input predecessor.


static void checkBlockedArrival()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord driver{7, 8}, branch{8, 8}, departure{8, 2}, sink{8, 0};
    constexpr Coord requester{7, 2}, load{7, 0};
    auto victim = connection(mesh, driver, sink);
    auto request = connection(mesh, requester, load);
    const auto original = mesh.line({driver, branch, {8, 6}, {8, 4}, departure, sink});
    Route requested{mesh.pin(requester, output_local, true),
                    mesh.jump(requester, departure, output_local, 71, 1, true),
                    mesh.jump(departure, sink, 71, anchor_node),
                    mesh.jump(sink, load, anchor_node)};
    mesh.ground(requested, load, anchor_node);
    // DST 72 reaches the input locally but has no physical JUMP into the Tile.
    mesh.arc(sink, CB_NODE_DST, 72, CB_NODE_LOCAL, input_local);
    addShortLanes(mesh, branch);
    mesh.finalize();
    mesh.store(victim, original);
    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    const std::vector<RouteCutNode> cuts{{departure, CB_NODE_SRC, requested[2].jump},
                                         {sink, CB_NODE_DST, anchor_node}};
    const auto before = work(Engine::preemption_replacement);
    require(!router.replacePreemptedRoutes(request, cuts, requested), "took the sole connected arrival");
    const auto states = work(Engine::preemption_replacement) - before;
    require(states < 10, "searched a disconnected arrival for " + std::to_string(states) + " states");
    expectPath(mesh.route(victim), original);
    mesh.audit();
}
// Reject the cut before deep replacement search when all connected arrivals are reserved.
// Called by case518() for an unreachable sink with a free local entry.

void case518()
{
    checkRemainingDistance();
    checkBlockedArrival();
}
// Test distance pruning with a viable final JUMP and with no available final JUMP.
// Called by runRoutingEngineRegression() for 5.18_replacement_checks_remaining_jump_distance.
}
