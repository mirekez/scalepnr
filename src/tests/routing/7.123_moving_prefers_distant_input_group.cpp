#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
static void checkInputGroup(bool nearby_capacity)
{
    Mesh mesh(24, 10);
    constexpr Coord first{1, 4}, second{2, 6}, original{21, 4}, load{21, 5};
    constexpr Coord nearby{3, 4}, halfway{12, 4};
    auto &driver = mesh.cell(first, "driver", {{"O", true}}, true);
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
    const auto short_path = mesh.line({first, nearby});
    const auto long_path = mesh.line({first, {7, 4}, halfway});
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
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
    startMovingStageTimers(router);
    std::string reason;
    require(router.routeWithDriverMoving(trigger, nullptr, &reason), reason);
    require(sink.coord == (nearby_capacity ? nearby : halfway),
            "Moving must prefer the distant input group and keep the old-site fallback");
    require(router.routeTaskIsComplete(trigger) && router.routeTaskIsComplete(input) &&
                router.routeTaskIsComplete(output), "both inputs and the output must be routed");
    expectPath(mesh.route(trigger), nearby_capacity ? short_path : long_path);
    mesh.audit();
}
// Check a sink whose two fixed drivers are grouped far from its routed output.
// Called by case7123() with the nearby placement available and unavailable.

void case7123()
{
    checkInputGroup(true);
    checkInputGroup(false);
}
// Exercise input proximity and the original placement search in Moving Trunks.
// Called by runRoutingEngineRegression() for 7.123_moving_prefers_distant_input_group.
} // namespace routing_engines
