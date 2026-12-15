#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
void case8139()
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
    mesh.finalize();

    auto &router = mesh.router;
    startMovingStageTimers(router);
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_input_cells.insert(&receiver);
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    const bool connected = router.routeWithDriverMoving(task, nullptr, &reason, nullptr, nullptr,
                                                        nullptr, &failure);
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
// Called by runRoutingEngineRegression() for 8.139_moving_routes_remote_held_input.
} // namespace routing_engines
