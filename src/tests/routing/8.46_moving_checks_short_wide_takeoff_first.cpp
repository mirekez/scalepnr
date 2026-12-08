#include "Mesh.h"

#include <array>

namespace routing_engines
{

void case846()
{
    using namespace fpga;
    Mesh mesh(20, 20);
    constexpr Coord driver{10, 3}, sink{10, 15};
    constexpr Coord fork{4, 13}, detour_end{4, 7}, first_decoy{11, 5}, second_decoy{11, 6};
    constexpr int decoy_dst = 70, lane_dst = 80, lanes = 14;
    auto task = connection(mesh, driver, sink);
    task.to->outline.fixed = true;
    const auto expected = mesh.line({driver, {3, 4}, {3, 9}, fork, sink});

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
            "deep reverse visits consumed the placed driver's wider probe");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Keep a free wider trunk by limiting the first reverse pass to nearby arrivals.
// Called by runRoutingEngineRegression() for 8.46_moving_checks_short_wide_takeoff_first.
// Each lane supplies distinct physical JUMPs in the expensive Takeoff searches.

} // namespace routing_engines
