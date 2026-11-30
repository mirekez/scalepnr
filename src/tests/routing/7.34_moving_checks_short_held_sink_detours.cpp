#include "Mesh.h"

namespace routing_engines
{

void case734()
{
    Mesh mesh;
    const Coord source{0, 0}, sibling_tile{0, 1}, sink{9, 0}, downstream{9, 1};
    auto &driver = mesh.cell(source, "moved_driver", {{"O", true}});
    auto &sibling = mesh.cell(sibling_tile, "sibling_sink", {{"I0", false}});
    auto &held = mesh.cell(sink, "held_sink", {{"I0", false}, {"O", true}});
    auto &consumer = mesh.cell(downstream, "request_sink", {{"I0", false}});
    auto &signal = mesh.net(driver, "O", sibling, "I0", "held_sink_detour");
    mesh.net(driver, "O", held, "I0", "held_sink_detour");
    auto &request_signal = mesh.net(held, "O", consumer, "I0", "enclosing_request");
    const auto seed = mesh.task(signal, driver, sibling);
    const auto request = mesh.task(request_signal, held, consumer);
    auto branch = mesh.task(signal, driver, held);
    branch.fanout = true;
    const auto seed_path = mesh.line({source, sibling_tile});
    const auto request_path = mesh.line({sink, downstream});
    const auto expected = mesh.line({source, {0, 4}, {4, 4}, {8, 4}, sink});

    constexpr std::array corridor{
        Coord{1, 0}, Coord{2, 0}, Coord{3, 0}, Coord{4, 0}, Coord{5, 0}, Coord{6, 0},
        Coord{7, 0}, Coord{8, 0}, Coord{8, 1}, Coord{7, 1}, Coord{6, 1}, Coord{5, 1},
        Coord{4, 1}, Coord{3, 1}, Coord{2, 1}, Coord{1, 1}, Coord{1, 2}, Coord{2, 2},
        Coord{3, 2}, Coord{4, 2}, Coord{5, 2}, Coord{6, 2}, Coord{7, 2}, Coord{8, 2},
    };
    constexpr int alternate_arrival = 33;
    mesh.jump(source, corridor.front(), output_local, landing_node, 0, true);
    for (size_t i = 1; i < corridor.size(); ++i)
        for (int dst : {landing_node, alternate_arrival})
        {
            mesh.jump(corridor[i - 1], corridor[i], dst);
            mesh.jump(corridor[i - 1], corridor[i], dst, alternate_arrival, 1);
        }
    mesh.finalize();
    mesh.store(seed, seed_path);
    mesh.store(request, request_path);

    auto &router = mesh.router;
    router.moving_stage = true;
    pnr::RouteDesign::BlockingRouteRepair enclosing_move(router, request, true);
    std::vector outputs{branch};
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    const auto before = work(Engine::moving_destination);
    const bool complete = router.rerouteMovedOutputs(outputs, &reason, failure);
    require(complete, reason);
    require(work(Engine::moving_destination) - before < 5000,
            "the short driver detour was delayed by the disconnected corridor");
    require(enclosing_move.finish(true) && driver.coord == source && held.coord == sink,
            "the displaced Fanout changed a held endpoint");
    expectPath(mesh.route(seed), seed_path);
    expectPath(mesh.route(request), request_path);
    expectPath(mesh.route(branch), expected);
    mesh.audit();
}
// Route a displaced Fanout through a short driver detour past a preferred disconnected exit.
// Called by runRoutingEngineRegression() for 7.34_moving_checks_short_held_sink_detours.
// Walk the corridor in order to connect both physical DST lanes to each following Crossbar.

} // namespace routing_engines
