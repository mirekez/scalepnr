#include "Mesh.h"
#include "MovingLimits.h"

#include <algorithm>

namespace routing_engines
{

// Reconnect a held Fanout through a LOCAL relay from a nearby or remote retained branch.
// Called by case853().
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
                 mesh.jump(retained, relay, anchor_node, relay_arrival, 1),
                 mesh.jump(relay, approach, bridge, last_approach, 2, true),
                 mesh.jump(approach, sink, last_approach)};
    mesh.arc(relay, CB_NODE_DST, relay_arrival, CB_NODE_LOCAL, bridge);
    mesh.ground(branch, sink, anchor_node);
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
        return event.contains("phase=nearby_retained_landing") && event.contains("success=true");
    }), "the short retained probe missed a free three-JUMP return");
    expectPath(mesh.route(stable), trunk);
    expectPath(mesh.route(request), branch);
    mesh.audit();
}

// Reach a held input through four JUMPs and a Landing with two JOINTs.
// Called by case853() to verify that both terminal relays fit the short probe.
static void checkTwoJointLanding()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(14, 12);
    constexpr Coord driver{2, 8}, retained{8, 8}, sibling{10, 8}, sink{5, 2};
    constexpr Coord first{5, 8}, second{4, 7}, third{8, 3};
    constexpr int first_joint = 11, last_joint = 25;
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto stable = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, retained, sibling});
    Route branch{trunk[0], trunk[1], mesh.jump(retained, first, anchor_node),
                 mesh.jump(first, second, anchor_node), mesh.jump(second, third, anchor_node),
                 mesh.jump(third, sink, anchor_node)};
    mesh.arc(sink, CB_NODE_DST, anchor_node, CB_NODE_JOINT, first_joint);
    mesh.arc(sink, CB_NODE_JOINT, first_joint, CB_NODE_JOINT, last_joint);
    mesh.arc(sink, CB_NODE_JOINT, last_joint, CB_NODE_LOCAL, input_local);
    branch.push_back(mesh.pin(sink, input_local, false));
    mesh.finalize();
    mesh.store(stable, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    require(tracePlacedMovingFixture(router, request, true, MovingForwardProbe::before_endpoint_relocation),
            "the held Fanout could not reach its two-JOINT Landing");
    // Identify the probe that reached the input before any remote branch search.
    // Called by checkTwoJointLanding() on each recorded routing decision.
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=nearby_retained_landing") && event.contains("success=true");
    }), "the short probe must include both JOINTs after four JUMPs");
    expectPath(mesh.route(stable), trunk);
    expectPath(mesh.route(request), branch);
    mesh.audit();
}

// Confirm that a short route can start at a distant retained branch when nearer branches also exist.
// Called by runRoutingEngineRegression() for 8.53_moving_checks_three_jump_return_for_held_fanout.
void case853()
{
    checkThreeJumpReturn(false);
    checkThreeJumpReturn(true);
    checkTwoJointLanding();
}

} // namespace routing_engines
