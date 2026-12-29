#include "Mesh.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"
#include "on_return.h"

#include <optional>
#include <utility>

namespace routing_engines
{
static void checkNearbyFeedback(bool near_available, bool occupied = false, bool adapted = false,
                                bool branched = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(20, 12);
    constexpr Coord fixed{1, 4}, original{5, 4}, near{3, 8}, far{18, 4};
    if (adapted)
    {
        auto &tile = mesh.tile(fixed);
        Element lut{.name = "logic", .type = ELEMENT_LUT5, .bitmap_pos = 2};
        Element adapter{.name = "adapter", .type = ELEMENT_MUXF7, .bitmap_pos = 2,
                        .elements_to_left = ELEMENT_MUXF7};
        lut.right_blockers[2] = 1 << 2;
        adapter.left_blockers[2] = 1 << 2;
        tile.tile_type->elements = {lut, adapter};
        tile.tile_type->pin_map.nodes[{"LUT6", "I0", 11}].setBit(input_local);
        tile.tile_type->pin_map.output_nodes[tile.getNodeNum("MUXF7", "O", 9)].setBit(output_local);
    }

    auto &receiver = mesh.cell(fixed, "receiver", {{"O", true}, {"I0", false}}, true,
                               "LUT6", adapted ? 11 : 3);
    auto *source = &receiver;
    if (adapted)
    {
        source = &mesh.cell(fixed, "adapter", {{"I1", false}, {"O", true}}, false, "MUXF7", 9);
        source->tile.clear();
        source->pos = -1;
        source->cell_ref->attributes["scalepnr_passthrough"] = "source";
        mesh.net(receiver, "O", *source, "I1", "dedicated").void_net = true;
        require(mesh.tile(fixed).tryAddAt(source, 9) == 9, "could not pack the source adapter");
    }

    auto &sink = mesh.cell(original, "sink", {{"I0", false}, {"O", true}}, true);
    receiver.outline.fixed = !branched;
    mesh.packable(far);
    if (near_available)
        mesh.packable(near);

    auto &input = mesh.net(*source, "O", sink, "I0", "trigger");
    auto &output = mesh.net(sink, "O", receiver, "I0", "return");
    auto trigger = mesh.task(input, *source, sink);
    auto feedback = mesh.task(output, sink, receiver);
    const auto outward = mesh.line({fixed, {2, 4}, {7, 4}, {13, 4}, far});
    mesh.line({far, {12, 4}, {6, 4}, fixed}, output_local, input_local, 1);
    mesh.line({fixed, {2, 4}, {2, 8}, near});
    mesh.line({near, fixed}, output_local, input_local, 1);
    std::optional<Transit> incumbent;
    if (occupied)
        incumbent = occupyJump(mesh, outward[1]);
    std::optional<Task> sibling;
    Route branch;
    if (branched)
    {
        auto &load = mesh.cell({1, 2}, "load", {{"I0", false}});
        mesh.net(*source, "O", load, "I0", "trigger");
        sibling = mesh.task(input, *source, load);
        branch = mesh.line({fixed, {1, 2}}, output_local, input_local, 2);
    }

    mesh.finalize();
    if (sibling)
        mesh.store(*sibling, branch);

    auto &router = mesh.router;
    router.route_preemption_enabled = occupied;
    router.route_todo.push_back(feedback);
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    startMovingStageTimers(router);
    unsigned driver_searches = 0;
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (entering && task.to == &sink && operation == "driverMoving")
            ++driver_searches;
    };
    // Count driver searches for the trigger while leaving placements untouched.
    // Called by RouteTaskObserver when a search starts or returns.
    const RouteTaskObserver::Callback callback(observe);
    const auto previous = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = previous; });
    std::string reason;
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(connected), reason);
    require(sink.coord == (near_available ? near : far),
            adapted ? "wrong feedback site behind the source adapter" : "wrong site for the feedback pair");
    require(receiver.coord == fixed && router.routeTaskIsComplete(trigger) &&
            router.routeTaskIsComplete(feedback) && !router.routeStageSearchCancelled(),
            "the move must complete both directions and keep the receiver fixed");
    if (sibling)
    {
        expectPath(mesh.route(*sibling), branch);
        require(driver_searches == 1, std::string(adapted ? "adapted" : "direct") +
                " output expected one fixed-site probe, got " + std::to_string(driver_searches));
    }

    if (incumbent)
        expectPath(mesh.route(incumbent->task), incumbent->bypass);
    mesh.audit();
}
// Check nearby feedback placement and preserve any existing branch without a second driver search.
// Called by case7114() with a direct or adapted output and optional nearby capacity.

void case7114()
{
    checkNearbyFeedback(true);
    checkNearbyFeedback(false);
    checkNearbyFeedback(true, true);
    checkNearbyFeedback(false, true);
    checkNearbyFeedback(true, false, true);
    checkNearbyFeedback(false, false, true);
    checkNearbyFeedback(true, false, false, true);
    checkNearbyFeedback(true, false, true, true);
}
// Compare direct and generated outputs with fixed and movable feedback receivers.
// Called by runRoutingEngineRegression() for 7.114_moving_prefers_nearby_feedback.
} // namespace routing_engines
