#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
static void checkRemoteInput(bool moving_trunks)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(16, 16);
    constexpr Coord source{12, 14};
    constexpr Coord sink{7, 1};
    auto &driver = mesh.cell(source, "driver", {{"O", true}}, true);
    auto &receiver = mesh.cell(sink, "held_sink", {{"I0", false}}, true);
    const auto endpoint_slots = std::pair{driver.pos, receiver.pos};
    auto &net = mesh.net(driver, "O", receiver, "I0", "held_remote");
    auto task = mesh.task(net, driver, receiver);
    const auto expected = mesh.line({source, {10, 13}, {8, 13}, {6, 12}, {4, 11},
        {1, 10}, {1, 9}, {0, 8}, {0, 7}, {0, 6}, {0, 5}, {1, 3}, {4, 2}, {5, 1}, sink});
    if (!moving_trunks)
    {
        constexpr Coord spare{8, 2};
        mesh.packable(spare);
        mesh.line({spare, sink}, output_local, input_local, 1);
    }
    mesh.finalize();

    auto &router = mesh.router;
    startMovingStageTimers(router);
    router.moving_stage = true;
    router.moving_trunks_stage = moving_trunks;
    router.route_progress_stage = moving_trunks ? MOVING_TRUNKS_STAGE_INDEX : MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(&receiver);
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    std::vector<Task> inputs{task};
    const bool connected = moving_trunks
        ? router.routeWithDriverMoving(task, nullptr, &reason, nullptr, nullptr, nullptr, &failure)
        : router.moveInputSources(inputs, &reason, failure, true);
    require(connected, reason);
    require(router.routeTaskIsComplete(task) && !router.routeStageSearchCancelled(),
            "Moving did not finish the remote input under the stage deadline");
    require(driver.coord == source && receiver.coord == sink &&
            std::pair{driver.pos, receiver.pos} == endpoint_slots,
            "Moving changed the placed endpoints despite a free wider route");
    expectPath(mesh.route(task), expected);
    router.moving_input_cells.erase(&receiver);
    mesh.audit();
}
// Finish a held input through fourteen physical JUMPs including a seven-Tile detour.
// Called by case8139() for a held sink in each Moving stage.

void case8139()
{
    checkRemoteInput(true);
    checkRemoteInput(false);
}
// Check the original endpoints even when Moving Fanouts can relocate the driver beside the sink.
// Called by runRoutingEngineRegression() for 8.139_moving_routes_remote_held_input.
} // namespace routing_engines
