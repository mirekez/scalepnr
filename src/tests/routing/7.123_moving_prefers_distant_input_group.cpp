#include "Mesh.h"
#include "MovingLimits.h"

#include <optional>

namespace routing_engines
{
// Check a sink whose two fixed drivers are grouped far from its routed output.
// Called by case7123() with the nearby placement available and unavailable.
static void checkInputGroup(bool nearby_capacity, bool fanout)
{
    Mesh mesh(24, 10);
    constexpr Coord first{1, 4}, second{2, 6}, original{21, 4}, load{21, 5};
    constexpr Coord nearby{3, 4}, halfway{12, 4};
    const Coord source = fanout ? Coord{1, 3} : first;
    auto &driver = mesh.cell(source, "driver", {{"O", true}}, true);
    auto &other = mesh.cell(second, "other", {{"O", true}}, true);
    auto &sink = mesh.cell(original, "sink", {{"I0", false}, {"I1", false}, {"O", true}}, true);
    auto &child = mesh.cell(load, "child", {{"I0", false}}, true);
    driver.outline.fixed = other.outline.fixed = child.outline.fixed = true;
    if (nearby_capacity)
        mesh.packable(nearby);
    mesh.packable(halfway);

    auto &trigger_net = mesh.net(driver, "O", sink, "I0", "trigger");
    auto &second_net = mesh.net(other, "O", sink, "I1", "second");
    auto &output_net = mesh.net(sink, "O", child, "I0", "output");
    auto trigger = mesh.task(trigger_net, driver, sink);
    auto input = mesh.task(second_net, other, sink, "I1");
    auto output = mesh.task(output_net, sink, child);
    std::optional<Task> sibling;
    Route retained;
    if (fanout)
    {
        trigger.fanout = true;
        auto &stable = mesh.cell({1, 5}, "stable", {{"I0", false}});
        stable.outline.fixed = true;
        mesh.net(driver, "O", stable, "I0", "trigger");
        sibling = mesh.task(trigger_net, driver, stable);
        retained = mesh.line({source, first, stable.coord});
    }

    const auto short_path = fanout ? mesh.line({source, first, nearby}) : mesh.line({first, nearby});
    const auto long_path = fanout ? mesh.line({source, first, {7, 4}, halfway})
                                  : mesh.line({first, {7, 4}, halfway});
    mesh.jump(second, nearby, output_local, 45, 1, true);
    mesh.arc(nearby, fpga::CB_NODE_DST, 45, fpga::CB_NODE_LOCAL, secondary_local);
    mesh.jump(second, {7, 6}, output_local, 45, 1, true);
    mesh.jump({7, 6}, halfway, 45, 45, 1);
    mesh.arc(halfway, fpga::CB_NODE_DST, 45, fpga::CB_NODE_LOCAL, secondary_local);
    mesh.line({nearby, {9, 4}, {15, 4}, load}, output_local, input_local, 2);
    mesh.line({halfway, {18, 4}, load}, output_local, input_local, 2);
    mesh.store(output, mesh.line({original, load}));
    mesh.finalize();

    auto &router = mesh.router;
    if (sibling)
        mesh.store(*sibling, retained);
    router.moving_stage = true;
    router.moving_trunks_stage = !fanout;
    router.route_progress_stage = fanout ? pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX
                                         : pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
    startMovingStageTimers(router);
    std::string reason;
    const bool complete = fanout ? router.routeWithSinkMoving(trigger, nullptr, &reason, false)
                                 : router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(complete, reason);
    if (sibling)
        expectPath(mesh.route(*sibling), retained);
    require(sink.coord == (nearby_capacity ? nearby : halfway),
            "Moving must prefer the distant input group and keep the old-site fallback");
    require(router.routeTaskIsComplete(trigger) && router.routeTaskIsComplete(input) &&
                router.routeTaskIsComplete(output), "both inputs and the output must be routed");
    expectPath(mesh.route(trigger), nearby_capacity ? short_path : long_path);
    mesh.audit();
}

// Exercise input proximity and the fallback search in both Moving stages.
// Called by runRoutingEngineRegression() for 7.123_moving_prefers_distant_input_group.
void case7123()
{
    checkInputGroup(true, false);
    checkInputGroup(false, false);
    checkInputGroup(true, true);
    checkInputGroup(false, true);
}
} // namespace routing_engines
