#include "Mesh.h"

namespace routing_engines
{
void case7115()
{
    Mesh mesh(26, 12);
    constexpr Coord source{22, 7}, original{24, 9}, turn{4, 7}, destination{22, 3};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(original, "receiver", {{"I0", false}}, true);
    driver.outline.fixed = true;
    mesh.packable(destination);
    auto &net = mesh.net(driver, "O", sink, "I0", "return_across_columns");
    auto task = mesh.task(net, driver, sink);
    const auto expected = mesh.line({source, turn, destination});
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    std::string reason;
    const bool moved = router.moveSinkAndReconnect(task, nullptr, &task, &reason);
    require(moved, "sink Moving failed to return across the 18-Tile span: " + reason);
    require(driver.coord == source && sink.coord == destination && router.routeTaskIsComplete(task),
            "sink Moving must finish at the only reachable placement without moving the driver");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Keep a sink on the driver's side of a wide area that offers no intermediate placement.
// Called by runRoutingEngineRegression() for 7.115_moving_returns_across_unplaceable_columns.

} // namespace routing_engines
