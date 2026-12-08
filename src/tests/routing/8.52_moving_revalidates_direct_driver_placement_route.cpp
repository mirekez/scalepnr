#include "Mesh.h"

namespace routing_engines
{

void case852()
{
    Mesh mesh(12, 10);
    constexpr Coord old_driver{1, 4}, new_driver{7, 4}, sink{8, 4};
    auto task = connection(mesh, old_driver, sink);
    task.to->outline.fixed = true;
    mesh.packable(new_driver);
    const auto expected = mesh.line({new_driver, sink});
    mesh.finalize();

    const auto before = work(Engine::moving_trunk);
    std::string reason;
    require(mesh.router.routeWithDriverMoving(task, nullptr, &reason), reason);
    const auto states = work(Engine::moving_trunk) - before;
    require(states == 1, "the direct placement route spent " + std::to_string(states) + " search states");
    require(task.from->coord == new_driver && task.to->coord == sink,
            "the connection did not use the direct driver placement");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Keep the one-JUMP route that Moving proved when it selected the driver placement.
// Called by runRoutingEngineRegression() for 8.52_moving_revalidates_direct_driver_placement_route.

} // namespace routing_engines
