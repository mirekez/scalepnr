#include "Mesh.h"

#include <array>

namespace routing_engines
{

void case721()
{
    Mesh mesh;
    constexpr Coord source{0, 4}, fork{3, 4}, stable_at{5, 4}, waiting_at{8, 6};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &stable = mesh.cell(stable_at, "stable", {{"I0", false}});
    auto &waiting = mesh.cell(waiting_at, "waiting", {{"I0", false}});
    auto &net = mesh.net(driver, "O", stable, "I0", "input");
    mesh.net(driver, "O", waiting, "I0", "input");
    const auto seed = mesh.task(net, driver, stable);
    auto branch = mesh.task(net, driver, waiting);
    branch.fanout = true;
    const auto trunk = mesh.line({source, fork, stable_at});
    const auto expected = mesh.line({source, waiting_at}, output_local, input_local, 1);

    constexpr std::array corridor{
        Coord{3, 5}, Coord{4, 5}, Coord{5, 5}, Coord{6, 5}, Coord{7, 5},
        Coord{7, 6}, Coord{6, 6}, Coord{5, 6}, Coord{4, 6}, Coord{3, 6},
        Coord{2, 6}, Coord{1, 6}, Coord{1, 7}, Coord{2, 7}, Coord{3, 7},
        Coord{4, 7}, Coord{5, 7}, Coord{6, 7},
    };
    constexpr int alternate_landing = 33;
    mesh.jump(fork, corridor.front(), landing_node);
    mesh.jump(fork, corridor.front(), landing_node, alternate_landing, 1);
    for (size_t index = 1; index < corridor.size(); ++index)
        for (int dst : {landing_node, alternate_landing})
        {
            mesh.jump(corridor[index - 1], corridor[index], dst);
            mesh.jump(corridor[index - 1], corridor[index], dst, alternate_landing, 1);
        }
    mesh.finalize();
    mesh.store(seed, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    const auto before = work(Engine::moving_destination);
    const bool completed = pnr::route_detail::traceMovingConnection(router, branch, true,
        pnr::route_detail::MovingForwardProbe::before_endpoint_relocation);
    require(completed, "the retained search limit hid the free second Takeoff");
    require(work(Engine::moving_destination) - before <= 32776,
            "probing the driver restarted a deep search after the retained limit");
    expectPath(mesh.route(seed), trunk);
    expectPath(mesh.route(branch), expected);
    mesh.audit();
}
// Check the driver's immediate exits after a retained-tree probe spends its allowance.
// Called by runRoutingEngineRegression() for 7.21_moving_keeps_driver_probe_after_retained_limit.

} // namespace routing_engines
