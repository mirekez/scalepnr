#include "Mesh.h"

namespace routing_engines
{
static void checkDriverLane(bool completed, bool reopened)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{2, 4}, sink_at{6, 4};
    constexpr int alternative_position = 11, alternative_output = 11;
    auto &driver = mesh.cell(source, "driver", {{"O", true}}, true);
    auto &resource = mesh.tile(source);
    auto &type = *resource.tile_type;
    type.elements.push_back({.name = "alternate_logic", .type = ELEMENT_LUT5, .bitmap_pos = 2});
    type.elements.push_back({.name = "alternate_extension", .type = ELEMENT_LUT1, .bitmap_pos = 2});
    type.pin_map.output_nodes[resource.getNodeNum("LUT6", "O", alternative_position)].setBit(alternative_output);
    auto &sink = mesh.cell(sink_at, "sink", {{"I0", false}});
    driver.outline.fixed = sink.outline.fixed = true;
    driver.pnr_completed = completed;
    driver.pnr_reopened = reopened;
    auto &net = mesh.net(driver, "O", sink, "I0", "trigger");
    auto trigger = mesh.task(net, driver, sink);
    const auto expected = mesh.line({source, sink_at}, alternative_output);
    mesh.finalize();
    resource.invalidatePlacementCaches();
    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    pnr::RouteDesign::MovingConnectionFailure parent;
    std::string reason;
    const bool routed = router.routeWithDriverMoving(trigger, nullptr, &reason, nullptr, nullptr, nullptr, &parent);
    require(driver.outline.fixed && driver.coord == source && sink.coord == sink_at,
            "Moving lost the placement freeze or changed Tiles");
    if (completed || reopened)
    {
        require(routed && router.routeTaskIsComplete(trigger), "failed to try another admitted lane: " + reason);
        require(driver.pos == alternative_position && !driver.pnr_completed && driver.pnr_reopened,
                "the driver must reopen in the only lane with a Takeoff");
        expectPath(mesh.route(trigger), expected);
    }
    else
        require(!routed && driver.pos == 3 && !router.routeTaskIsComplete(trigger),
                "Moving changed a fixed driver without a prior admission");
    mesh.audit();
}
// Exercise an alternate Takeoff on the original Tile under each placement constraint.
// Called by case8119() for a completed, reopened and permanently fixed driver.

void case8119()
{
    checkDriverLane(true, false);
    checkDriverLane(false, true);
    checkDriverLane(false, false);
}
// Require the alternate lane only when Moving may reopen the previous placement.
// Called by runRoutingEngineRegression() for 8.119.
}
