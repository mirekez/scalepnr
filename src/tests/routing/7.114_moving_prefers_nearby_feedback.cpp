#include "Mesh.h"
#include "MovingLimits.h"

#include <optional>

namespace routing_engines
{
static void checkNearbyFeedback(bool near_available, bool occupied = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(20, 12);
    constexpr Coord fixed{1, 4}, original{5, 4}, near{3, 8}, far{18, 4};
    auto &receiver = mesh.cell(fixed, "receiver", {{"O", true}, {"I0", false}}, true);
    auto &sink = mesh.cell(original, "sink", {{"I0", false}, {"O", true}}, true);
    receiver.outline.fixed = true;
    mesh.packable(far);
    if (near_available)
        mesh.packable(near);

    auto &input = mesh.net(receiver, "O", sink, "I0", "trigger");
    auto &output = mesh.net(sink, "O", receiver, "I0", "return");
    auto trigger = mesh.task(input, receiver, sink);
    auto feedback = mesh.task(output, sink, receiver);
    const auto outward = mesh.line({fixed, {2, 4}, {7, 4}, {13, 4}, far});
    mesh.line({far, {12, 4}, {6, 4}, fixed}, output_local, input_local, 1);
    mesh.line({fixed, {2, 4}, {2, 8}, near});
    mesh.line({near, fixed}, output_local, input_local, 1);
    std::optional<Transit> incumbent;
    if (occupied)
        incumbent = occupyJump(mesh, outward[1]);
    mesh.finalize();

    auto &router = mesh.router;
    router.route_preemption_enabled = occupied;
    router.route_todo.push_back(feedback);
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    startMovingStageTimers(router);
    std::string reason;
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(connected), reason);
    require(sink.coord == (near_available ? near : far), "wrong site for the feedback pair");
    require(receiver.coord == fixed && router.routeTaskIsComplete(trigger) &&
            router.routeTaskIsComplete(feedback) && !router.routeStageSearchCancelled(),
            "the move must complete both directions and keep the receiver fixed");
    if (incumbent)
        expectPath(mesh.route(incumbent->task), incumbent->bypass);
    mesh.audit();
}
// Test a nearby feedback loop with a more distant site in the original search direction.
// Called by case7114() with and without capacity at the nearby site.

void case7114()
{
    checkNearbyFeedback(true);
    checkNearbyFeedback(false);
    checkNearbyFeedback(true, true);
    checkNearbyFeedback(false, true);
}
// Keep both directions short when possible and retain the ordinary search otherwise.
// Called by runRoutingEngineRegression() for 7.114_moving_prefers_nearby_feedback.
} // namespace routing_engines
