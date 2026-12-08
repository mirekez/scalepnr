#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

void case778()
{
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord driver_tile{1, 1}, sink_tile{1, 2}, sibling_tile{0, 0};
    constexpr Coord parent_tile{2, 1};
    auto &driver = mesh.cell(driver_tile, "moved_driver", {{"I0", false}, {"O", true}});
    auto &sink = mesh.cell(sink_tile, "output_sink", {{"I0", false}});
    auto &sibling = mesh.cell(sibling_tile, "routed_sibling", {{"I0", false}});
    auto &parent_driver = mesh.cell(parent_tile, "parent_driver", {{"O", true}});
    auto &signal = mesh.net(driver, "O", sibling, "I0", "displaced_output");
    mesh.net(driver, "O", sink, "I0", "displaced_output");
    auto &parent_signal = mesh.net(parent_driver, "O", driver, "I0", "moving_input");
    const auto retained = mesh.task(signal, driver, sibling);
    const auto parent = mesh.task(parent_signal, parent_driver, driver);
    auto output = mesh.task(signal, driver, sink);
    output.fanout = true;
    const auto trunk = mesh.line({driver_tile, {0, 1}, sibling_tile});
    const auto trigger = mesh.line({parent_tile, driver_tile});
    const auto expected = mesh.line({driver_tile, {1, 8}, {2, 8}, {7, 6}, {6, 3}, sink_tile});
    mesh.finalize();
    mesh.store(retained, trunk);
    mesh.store(parent, trigger);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(&driver);
    pnr::RouteDesign::ActiveRouteRequest enclosing_move(router, parent, true);
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::vector<Task> outputs{output};
    std::string reason;
    const bool complete = router.rerouteMovedOutputs(outputs, &reason, failure);
    require(complete, reason);
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_END phase=source_backward ") &&
               event.contains("displaced_output") && event.contains("wide_takeoff=true") &&
               event.contains("success=true");
    }), "the displaced Fanout skipped the free wider Takeoff in its placed probe");
    require(enclosing_move.finish(true) && driver.coord == driver_tile && sink.coord == sink_tile,
            "reconnecting the displaced Fanout changed a placement");
    expectPath(mesh.route(output), expected);
    expectPath(mesh.route(retained), trunk);
    expectPath(mesh.route(parent), trigger);
    mesh.audit();
}
// Reconnect a displaced Fanout by its only free Takeoff within seven Tiles of the mapped endpoints.
// Called by runRoutingEngineRegression() for 7.78_moving_probes_wider_displaced_output.

} // namespace routing_engines
