#include "Mesh.h"

#include <array>

namespace routing_engines
{

static void checkWiderTrunkOptions(bool add_nearby_placement)
{
    using namespace fpga;
    Mesh mesh(20, 18);
    constexpr Coord driver{12, 10}, outside{5, 6}, turn{5, 7}, relay{5, 13};
    constexpr Coord approach{12, 9}, previous{5, 5}, sink{11, 4};
    constexpr int arrival = 70, terminal_arrival = 71;
    auto task = connection(mesh, driver, sink);
    Route expected{mesh.pin(driver, output_local, true),
                   mesh.jump(driver, outside, output_local, arrival, 0, true),
                   mesh.jump(outside, {5, 8}, arrival, arrival),
                   mesh.jump({5, 8}, {6, 8}, arrival, arrival),
                   mesh.jump({6, 8}, turn, arrival, arrival),
                   mesh.jump(turn, relay, arrival, arrival),
                   mesh.jump(relay, approach, arrival, arrival),
                   mesh.jump(approach, previous, arrival, arrival),
                   mesh.jump(previous, sink, arrival, terminal_arrival)};
    mesh.ground(expected, sink, terminal_arrival);
    Coord expected_driver = driver;
    if (add_nearby_placement)
    {
        constexpr Coord nearby_placement{11, 3};
        constexpr int nearby_arrival = 72;
        mesh.packable(nearby_placement);
        expected_driver = nearby_placement;
        expected = {mesh.pin(nearby_placement, output_local, true),
                    mesh.jump(nearby_placement, sink, output_local, nearby_arrival, 0, true)};
        mesh.ground(expected, sink, nearby_arrival);
    }
    constexpr std::array dead_end_corridors{
        std::array{Coord{10, 4}, Coord{10, 3}, Coord{10, 2}},
        std::array{Coord{12, 4}, Coord{13, 3}, Coord{13, 2}},
    };
    constexpr int decoy_arrival = 92, lanes = 14;
    for (const auto &corridor : dead_end_corridors)
    {
        const auto into_sink = mesh.jump(corridor.front(), sink, decoy_arrival, terminal_arrival);
        for (int lane = 0; lane < lanes; ++lane)
        {
            mesh.arc(corridor.front(), CB_NODE_DST, decoy_arrival + lane, CB_NODE_SRC, into_sink.jump);
            for (size_t hop = 1; hop < corridor.size(); ++hop)
            {
                const auto edge = mesh.jump(corridor[hop], corridor[hop - 1], decoy_arrival,
                                            decoy_arrival + lane, lane);
                for (int input = 1; input < lanes; ++input)
                    mesh.arc(corridor[hop], CB_NODE_DST, decoy_arrival + input, CB_NODE_SRC, edge.jump);
            }
        }
    }
    mesh.finalize();
    std::string reason;
    const auto before = work(Engine::moving_trunk);
    const bool connected = mesh.router.routeWithDriverMoving(task, nullptr, &reason);
    const auto states = work(Engine::moving_trunk) - before;
    require(connected, reason + " (" + std::to_string(states) + " states)");
    require(states >= pnr::route_detail::full_search_states_per_hop, "the first reverse probe finished too early");
    require(states < 8000, "placed wider path spent " + std::to_string(states) + " states");
    expectPath(mesh.route(task), expected);
    require(task.from->coord == expected_driver && task.to->coord == sink,
            "Moving chose a different endpoint placement");
    mesh.audit();
}
// Complete a placed trunk after the initial seven-Tile probes exhaust their states.
// Called by case869() with and without a one-JUMP relocation.
// The disconnected corridors need a directed arc from every lane to each successor.

void case869()
{
    checkWiderTrunkOptions(false);
    checkWiderTrunkOptions(true);
}
// Check the bounded placed retry and the short relocation preferred ahead of it.
// Called by runRoutingEngineRegression() for 8.69_moving_bounds_wider_trunk_retry.

}
