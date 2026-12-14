#include "Mesh.h"
#include "RouteMoving.h"

#include <array>
#include <iostream>

namespace routing_engines
{

void case885()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord trigger_source{0, 4}, old_sink{9, 4}, new_sink{8, 4};
    constexpr Coord old_middle{2, 6}, new_middle{6, 5};
    constexpr Coord old_driver{2, 8}, new_driver{4, 6};
    constexpr Coord input_source{1, 7}, side_sink{7, 8};
    constexpr int middle_arrival = 76, driver_arrival = 77, side_arrival = 78;

    auto &trigger = mesh.cell(trigger_source, "trigger", {{"O", true}});
    auto &sink = mesh.cell(old_sink, "sink", {{"I0", false}, {"I1", false}}, true);
    auto &middle = mesh.cell(old_middle, "middle", {{"I0", false}, {"O", true}}, true);
    auto &driver = mesh.cell(old_driver, "driver", {{"I0", false}, {"O", true}}, true);
    auto &input = mesh.cell(input_source, "input", {{"O", true}});
    auto &side = mesh.cell(side_sink, "side", {{"I0", false}});
    trigger.outline.fixed = input.outline.fixed = side.outline.fixed = true;
    for (const Coord candidate : {new_sink, new_middle, new_driver})
        mesh.packable(candidate);

    auto trigger_task = mesh.task(mesh.net(trigger, "O", sink, "I0", "trigger"), trigger, sink);
    auto middle_task = mesh.task(mesh.net(middle, "O", sink, "I1", "middle"), middle, sink, "I1");
    auto &driver_net = mesh.net(driver, "O", middle, "I0", "driver");
    auto driver_task = mesh.task(driver_net, driver, middle);
    auto side_task = mesh.task(mesh.net(driver, "O", side, "I0", "driver"), driver, side);
    auto input_task = mesh.task(mesh.net(input, "O", driver, "I0", "input"), input, driver);

    const auto branch = [&](Coord from, Coord to, int arrival, int pin, int lane)
    {
        Route route{mesh.pin(from, output_local, true),
                    mesh.jump(from, to, output_local, arrival, lane, true)};
        mesh.ground(route, to, arrival, pin);
        return route;
    };
    // Install a source, its JUMP and the exact sink LOCAL for one connection.
    // Called for every old and relocated connection in case885().

    const auto trigger_route = mesh.line({trigger_source, {4, 4}, new_sink});
    const auto old_middle_route = branch(old_middle, old_sink, middle_arrival, secondary_local, 0);
    const auto new_middle_route = branch(new_middle, new_sink, middle_arrival, secondary_local, 0);
    const auto old_driver_route = branch(old_driver, old_middle, driver_arrival, input_local, 0);
    Route new_driver_route{mesh.pin(new_driver, output_local, true),
                           mesh.jump(new_driver, {4, 5}, output_local, landing_node, 0, true),
                           mesh.jump({4, 5}, {5, 5}, landing_node),
                           mesh.jump({5, 5}, new_middle, landing_node, driver_arrival)};
    mesh.ground(new_driver_route, new_middle, driver_arrival, input_local);
    const auto old_input_route = branch(input_source, old_driver, landing_node, input_local, 0);
    const auto new_input_route = branch(input_source, new_driver, landing_node, input_local, 1);
    const auto old_side_route = branch(old_driver, side_sink, side_arrival, input_local, 1);
    const auto new_side_route = branch(new_driver, side_sink, side_arrival, input_local, 1);

    // Give the reverse search several arrivals through a corridor without a driver placement.
    constexpr std::array decoy_tiles{Coord{1, 7}, Coord{2, 7}, Coord{3, 7},
                                      Coord{4, 7}, Coord{5, 7}, Coord{6, 7}, new_middle};
    constexpr int decoy_arrival = 100, lanes = 4;
    for (size_t tile = 1; tile < decoy_tiles.size(); ++tile)
        for (int lane = 0; lane < lanes; ++lane)
        {
            const auto edge = mesh.jump(decoy_tiles[tile - 1], decoy_tiles[tile],
                                        decoy_arrival, decoy_arrival + lane, lane);
            for (int other = 1; other < lanes; ++other)
                mesh.arc(edge.from, CB_NODE_DST, decoy_arrival + other, CB_NODE_SRC, edge.jump);
            if (edge.to == new_middle)
                mesh.arc(edge.to, CB_NODE_DST, edge.dst, CB_NODE_LOCAL, input_local);
        }
    mesh.finalize();
    mesh.store(middle_task, old_middle_route);
    mesh.store(driver_task, old_driver_route);
    mesh.store(input_task, old_input_route);
    mesh.store(side_task, old_side_route);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    const auto backward_before = work(Engine::backward_join);
    const auto trunks_before = work(Engine::moving_trunk);
    std::string reason;
    const bool complete = router.moveSinkAndReconnect(trigger_task, nullptr, &trigger_task, &reason);
    require(complete, "recursive placement did not finish: " + reason);
    require(sink.coord == new_sink && middle.coord == new_middle && driver.coord == new_driver,
            "Moving did not relocate both upstream drivers");
    expectPath(mesh.route(trigger_task), trigger_route);
    expectPath(mesh.route(middle_task), new_middle_route);
    expectPath(mesh.route(driver_task), new_driver_route);
    expectPath(mesh.route(input_task), new_input_route);
    expectPath(mesh.route(side_task), new_side_route);
    const auto backward = work(Engine::backward_join) - backward_before;
    const auto trunks = work(Engine::moving_trunk) - trunks_before;
    std::cout << "recursive moving expansions backward=" << backward << " trunks=" << trunks << '\n';
    require(backward <= 192, "recursive moving expanded too many backward join states");
    require(trunks <= 24, "recursive moving expanded too many trunk states");
    mesh.audit();
}
// Route through two recursive driver moves and reconnect the outer driver's displaced fanout.
// Called by runRoutingEngineRegression() for 8.85_recursive_moving_performance.

} // namespace routing_engines
