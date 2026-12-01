#include "Mesh.h"

namespace routing_engines
{

void case733()
{
    Mesh mesh;
    const Coord source{0, 4}, fork{3, 4}, second_fork{4, 4}, stable{5, 4};
    const Coord sink{8, 6}, downstream{9, 6};
    auto &driver = mesh.cell(source, "moved_driver", {{"O", true}});
    auto &sibling = mesh.cell(stable, "stable_sink", {{"I0", false}});
    auto &held = mesh.cell(sink, "held_sink", {{"I0", false}, {"O", true}});
    auto &parent_sink = mesh.cell(downstream, "parent_sink", {{"I0", false}});
    auto &net = mesh.net(driver, "O", sibling, "I0", "displaced_output");
    mesh.net(driver, "O", held, "I0", "displaced_output");
    auto &parent_net = mesh.net(held, "O", parent_sink, "I0", "parent_request");
    auto branch = mesh.task(net, driver, held);
    branch.fanout = true;
    const auto seed = mesh.task(net, driver, sibling);
    const auto parent = mesh.task(parent_net, held, parent_sink);
    const auto seed_path = mesh.line({source, fork, second_fork, stable});
    const auto parent_path = mesh.line({sink, downstream});
    const auto expected = mesh.line({source, {0, 1}, {4, 1}, sink}, output_local, input_local, 1);

    constexpr std::array corridor{
        Coord{3, 5}, Coord{4, 5}, Coord{5, 5}, Coord{6, 5}, Coord{7, 5}, Coord{8, 5},
        Coord{7, 6}, Coord{6, 6}, Coord{5, 6}, Coord{4, 6}, Coord{3, 6}, Coord{2, 6},
        Coord{1, 6}, Coord{1, 7}, Coord{2, 7}, Coord{3, 7}, Coord{4, 7}, Coord{5, 7},
        Coord{6, 7}, Coord{7, 7}, Coord{8, 7}, Coord{8, 8}, Coord{7, 8}, Coord{6, 8},
    };
    constexpr int other_arrival = 33;
    for (const auto anchor : {fork, second_fork, stable})
    {
        mesh.jump(anchor, corridor.front(), landing_node);
        mesh.jump(anchor, corridor.front(), landing_node, other_arrival, 1);
    }
    for (size_t i = 1; i < corridor.size(); ++i)
        for (int dst : {landing_node, other_arrival})
        {
            mesh.jump(corridor[i - 1], corridor[i], dst);
            mesh.jump(corridor[i - 1], corridor[i], dst, other_arrival, 1);
        }
    mesh.finalize();
    mesh.store(seed, seed_path);
    mesh.store(parent, parent_path);

    auto &router = mesh.router;
    router.moving_stage = true;
    pnr::RouteDesign::BlockingRouteRepair enclosing_move(router, parent, true);
    std::vector outputs{branch};
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    const auto before = work(Engine::moving_destination);
    const bool complete = router.rerouteMovedOutputs(outputs, &reason, failure);
    require(complete, reason);
    require(work(Engine::moving_destination) - before <= 32768,
            "the protected output exceeded the shared branch and driver allowance");
    require(enclosing_move.finish(true) && driver.coord == source && held.coord == sink,
            "the displaced Fanout changed a held endpoint");
    expectPath(mesh.route(seed), seed_path);
    expectPath(mesh.route(parent), parent_path);
    expectPath(mesh.route(branch), expected);
    mesh.audit();
}
// Recover a displaced Fanout through a multi-jump driver Takeoff while its sink is held.
// Called by runRoutingEngineRegression() for 7.33_moving_traces_driver_to_held_sink.

} // namespace routing_engines
