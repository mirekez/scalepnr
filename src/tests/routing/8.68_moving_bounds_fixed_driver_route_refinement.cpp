#include "Mesh.h"

#include <algorithm>
#include <array>

namespace routing_engines
{

void case868()
{
    using namespace fpga;
    Mesh mesh(28, 16);
    constexpr Coord original{6, 5}, selected{24, 1}, sink{8, 10}, relay{19, 9};
    constexpr int short_arrival = 70, long_arrival = 71, finish = 72;
    auto task = connection(mesh, original, sink);
    task.to->outline.fixed = true;
    mesh.packable(selected);
    Route selected_route{mesh.pin(selected, output_local, true),
                         mesh.jump(selected, {19, 6}, output_local, short_arrival, 0, true),
                         mesh.jump({19, 6}, {19, 7}, short_arrival, short_arrival),
                         mesh.jump({19, 7}, relay, short_arrival, short_arrival),
                         mesh.jump(relay, sink, short_arrival, finish)};
    mesh.ground(selected_route, sink, finish);
    Route fixed_route{mesh.pin(selected, output_local, true),
                      mesh.jump(selected, {25, 2}, output_local, long_arrival, 1, true),
                      mesh.jump({25, 2}, {20, 7}, long_arrival, long_arrival),
                      mesh.jump({20, 7}, {20, 8}, long_arrival, long_arrival),
                      mesh.jump({20, 8}, relay, long_arrival, long_arrival),
                      mesh.jump(relay, sink, long_arrival, finish)};
    mesh.ground(fixed_route, sink, finish);

    constexpr std::array decoy{Coord{15, 7}, Coord{14, 7}, Coord{13, 7}, Coord{12, 7},
                               Coord{11, 7}, Coord{10, 7}, Coord{9, 7}, Coord{8, 7}};
    constexpr int first_decoy = 90, lanes = 10;
    for (int lane = 0; lane < lanes; ++lane)
        mesh.jump(decoy.front(), relay, first_decoy + lane, short_arrival, 3);
    for (size_t hop = 1; hop < decoy.size(); ++hop)
        for (int lane = 0; lane < lanes; ++lane)
        {
            const auto departure = mesh.jump(decoy[hop], decoy[hop - 1], first_decoy,
                                             first_decoy + lane, lane);
            for (int arrival = 1; arrival < lanes; ++arrival)
                mesh.arc(decoy[hop], CB_NODE_DST, first_decoy + arrival, CB_NODE_SRC, departure.jump);
        }
    mesh.finalize();
    const auto before = work(Engine::moving_trunk);
    std::string reason;
    const bool routed = mesh.router.routeWithDriverMoving(task, nullptr, &reason);
    const auto states = work(Engine::moving_trunk) - before;
    require(routed, reason);
    require(states < 8000, "fixed driver route refinement spent " + std::to_string(states) + " states");
    const size_t jumps = std::ranges::count_if(mesh.route(task), [](const Wire &wire)
    {
        return wire.from != wire.to;
    });
    // Count the physical JUMPs in the published route.
    // Called for each fragment when checking the final driver route.
    require(jumps <= 5, "Moving published a route longer than its fixed-placement proof");
    require(task.from->coord == selected && task.to->coord == sink, "the driver chose a different placement");
    mesh.audit();
}
// Exercise a longer fixed driver route after a shorter placement proof.
// Called by runRoutingEngineRegression() for 8.68_moving_bounds_fixed_driver_route_refinement.
}
