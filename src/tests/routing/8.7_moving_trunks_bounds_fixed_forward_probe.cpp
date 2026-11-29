#include "Mesh.h"

#include <array>

namespace routing_engines
{

// Bound an unsuccessful fixed-position probe before searching backward for a legal Takeoff.
// Called by runRoutingEngineRegression() for 8.7_moving_trunks_bounds_fixed_forward_probe.
// Each successive Crossbar needs two distinct arrivals and departures to exercise branching.
void case87()
{
    using namespace fpga;
    Mesh mesh;
    constexpr std::array<Coord, 18> corridor{{
        {0, 1}, {1, 1}, {2, 1}, {3, 1}, {4, 1}, {5, 1}, {6, 1}, {7, 1}, {8, 1},
        {8, 2}, {7, 2}, {6, 2}, {5, 2}, {4, 2}, {3, 2}, {2, 2}, {1, 2}, {0, 2}}};
    const Coord alternate{7, 8}, sink{8, 8};
    auto &driver = mesh.cell(corridor.front(), "driver", {{"O", true}}, true);
    auto &load = mesh.cell(sink, "sink", {{"I0", false}});
    load.outline.fixed = true;
    auto &net = mesh.net(driver, "O", load, "I0", "data");
    auto task = mesh.task(net, driver, load);
    mesh.packable(alternate);
    const auto expected = mesh.line({alternate, sink});
    constexpr int other_landing = 33;
    mesh.jump(corridor[0], corridor[1], output_local, landing_node, 0, true);
    mesh.jump(corridor[0], corridor[1], output_local, other_landing, 1, true);
    for (size_t i = 1; i + 1 < corridor.size(); ++i)
        for (int arrival : {landing_node, other_landing})
        {
            mesh.jump(corridor[i], corridor[i + 1], arrival, landing_node, 0);
            mesh.jump(corridor[i], corridor[i + 1], arrival, other_landing, 1);
        }
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    const auto before = work(Engine::moving_destination);
    require(!pnr::route_detail::traceMovingConnection(router, task),
            "the disconnected corridor unexpectedly reached Grounding");
    const auto expanded = work(Engine::moving_destination) - before;
    require(expanded > 0 && expanded <= 32768,
            "the current-placement probe expanded " + std::to_string(expanded) + " states");
    std::string reason;
    const bool routed = router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(routed, reason);
    require(driver.coord == alternate && load.coord == sink,
            "backward tracing did not find the alternate Takeoff");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}

} // namespace routing_engines
