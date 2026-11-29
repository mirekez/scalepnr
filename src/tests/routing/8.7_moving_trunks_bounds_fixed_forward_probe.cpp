#include "Mesh.h"

#include <array>

namespace routing_engines
{

// Check a standalone bounded probe and one driver-only Repair probe before backward Moving.
// Called by case87() for the standalone trunk and the recursive destination input.
// Each successive Crossbar needs two distinct arrivals and departures to exercise branching.
static void checkBackwardFallback(bool recursive_input)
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
    router.moving_stage = true;
    router.moving_trunks_stage = !recursive_input;
    std::string reason;
    const auto before = work(Engine::moving_destination);
    const auto fixed_before = work(Engine::trace_forward);
    if (recursive_input)
    {
        std::vector inputs{task};
        const bool routed = router.moveInputSources(inputs, &reason);
        require(routed, reason);
        require(!router.moving_trunks_stage,
                "recursive Moving Trunks leaked into Moving destinations");
    }
    else
    {
        require(!pnr::route_detail::traceMovingConnection(router, task),
                "the disconnected corridor unexpectedly reached Grounding");
        const bool routed = router.moveUnfinishedTrunk(task, nullptr, &reason);
        require(routed, reason);
    }
    const auto expanded = work(Engine::moving_destination) - before;
    if (recursive_input)
    {
        require(work(Engine::trace_forward) > fixed_before,
                "Repair skipped the fixed-position probe");
        require(expanded == 0,
                "Repair repeated the same driver-only search for " +
                    std::to_string(expanded) + " Moving states");
    }

    else
        require(expanded > 0 && expanded <= 32768,
                "the standalone probe expanded " + std::to_string(expanded) + " states");
    require(driver.coord == alternate && load.coord == sink,
            "backward tracing did not find the alternate Takeoff");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}

// Check that both the standalone trunk and the recursive input use a bounded fixed-position probe.
// Called by runRoutingEngineRegression() for 8.7_moving_trunks_bounds_fixed_forward_probe.
void case87()
{
    checkBackwardFallback(false);
    checkBackwardFallback(true);
}

} // namespace routing_engines
