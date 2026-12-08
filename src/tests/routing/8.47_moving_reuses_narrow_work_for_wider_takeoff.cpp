#include "Mesh.h"

#include <algorithm>
#include <array>

namespace routing_engines
{

void case847()
{
    using namespace fpga;
    Mesh mesh(20, 20);
    constexpr Coord driver{10, 3}, sink{10, 15};
    constexpr Coord fork{4, 13}, detour_end{4, 7}, first_decoy{11, 5}, second_decoy{11, 6};
    constexpr int decoy_dst = 70, lane_dst = 80, lanes = 14;
    auto task = connection(mesh, driver, sink);
    task.to->outline.fixed = true;

    mesh.line({driver, {3, 4}, {3, 5}, {3, 6}, {3, 7},
               {3, 8}, {3, 9}, {3, 10}, fork, sink});

    Coord arrival = fork;
    for (int y = 12; y >= detour_end.y; --y)
    {
        const Coord predecessor{4, y};
        mesh.jump(predecessor, arrival, landing_node, landing_node, 1);
        arrival = predecessor;
    }
    mesh.jump(first_decoy, detour_end, decoy_dst, landing_node, 2);
    mesh.jump(second_decoy, detour_end, decoy_dst, landing_node, 3);
    constexpr std::array corridor{Coord{10, 4}, Coord{10, 5}, Coord{9, 5}, Coord{8, 5},
                                  Coord{8, 4}, Coord{9, 4}};
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(driver, corridor.front(), output_local, lane_dst + lane, lane, true);
        for (size_t index = 1; index < corridor.size(); ++index)
            for (int previous = 0; previous < lanes; ++previous)
                mesh.jump(corridor[index - 1], corridor[index], lane_dst + previous, lane_dst + lane, lane);
        mesh.jump(corridor.back(), first_decoy, lane_dst + lane, decoy_dst);
        mesh.jump(corridor.back(), second_decoy, lane_dst + lane, decoy_dst);
    }
    constexpr Coord alternate{10, 16};
    mesh.packable(alternate);
    mesh.line({alternate, sink}, output_local, input_local, 1);
    mesh.finalize();

    std::string reason;
    const bool routed = mesh.router.routeWithDriverMoving(task, nullptr, &reason);
    require(routed, reason);
    require(task.from->coord == driver && task.to->coord == sink,
            "the driver moved before the wider placed route could complete");
    const auto &route = mesh.route(task);
    require(std::ranges::any_of(route, [&](const auto &wire)
    { return wire.from == fork && wire.to == sink && wire.jump >= 0; }),
            "the held solution did not use the wider Grounding arrival");
    mesh.audit();
}
// Keep an existing driver when a wider reverse proof can finish with unused narrow work.
// Called by runRoutingEngineRegression() for 8.47_moving_reuses_narrow_work_for_wider_takeoff.
// Each lane has its own resolved SRC and DST and must be wired into each adjacent Crossbar.

} // namespace routing_engines
