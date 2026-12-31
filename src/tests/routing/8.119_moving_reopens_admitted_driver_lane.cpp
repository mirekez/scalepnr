#include "Mesh.h"

namespace routing_engines
{
// Require a connected Takeoff on the original Tile, even if the old lane has a free first JUMP.
// Called by case8119() for admitted and permanently fixed drivers, including a rejected nearby position.
// Each lane has its own physical JUMP and needs separate arcs from the preceding Crossbar.
static void checkDriverLane(bool completed, bool reopened, bool distant = false,
                            bool nearby = false, bool isolated_exit = false)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{distant ? 0 : 2, 4}, sink_at{distant ? 9 : 6, 4};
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
    const auto expected = distant
        ? mesh.line({source, {1, 4}, {2, 4}, {3, 4}, {4, 4}, {5, 4}, {6, 4}, {7, 4}, {8, 4}, sink_at},
                    alternative_output)
        : mesh.line({source, sink_at}, alternative_output);
    if (distant)
    {
        // The old lane can reach a free pair of Tiles with no path to the sink.
        if (isolated_exit)
        {
            mesh.jump(source, {0, 3}, output_local, 64, 1, true);
            mesh.jump({0, 3}, {1, 3}, 64, 64, 1);
            mesh.jump({1, 3}, {0, 3}, 64, 64, 1);
        }

        // A packable slot can still have no Takeoff into the traced suffix.
        if (nearby)
            mesh.packable({8, 5});

        // A second approach offers many short paths but no usable driver output.
        constexpr int first = 80, lanes = 8;
        mesh.arc({8, 4}, CB_NODE_DST, first, CB_NODE_SRC, expected[9].jump);
        const auto turn = mesh.jump({8, 5}, {8, 4}, first, first);
        for (int lane = 1; lane < lanes; ++lane)
            mesh.arc({8, 5}, CB_NODE_DST, first + lane, CB_NODE_SRC, turn.jump);
        for (int x = 0; x < 8; ++x)
            for (int lane = 0; lane < lanes; ++lane)
            {
                const auto edge = mesh.jump({x, 5}, {x + 1, 5}, first, first + lane, lane);
                for (int dst = 1; dst < lanes; ++dst)
                    mesh.arc({x, 5}, CB_NODE_DST, first + dst, CB_NODE_SRC, edge.jump);
            }

    }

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

// Check both kinds of failed Takeoff with and without a nearby packable slot.
// Called by runRoutingEngineRegression() for 8.119.
void case8119()
{
    checkDriverLane(true, false);
    checkDriverLane(false, true);
    checkDriverLane(false, false);
    checkDriverLane(true, false, true);
    checkDriverLane(true, false, true, true);
    checkDriverLane(true, false, true, false, true);
    checkDriverLane(true, false, true, true, true);
}
}
