#include "Mesh.h"

#include <array>

namespace routing_engines
{

void case844()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(20, 18);
    constexpr Coord source{10, 3}, sink{10, 14}, decoy{11, 4};
    constexpr int decoy_arrival = 70, lane_dst = 80, lanes = 14;
    auto task = connection(mesh, source, sink);
    task.to->outline.fixed = true;
    const auto expected = mesh.line({source, {4, 4}, {4, 5}, {4, 6}, {4, 7},
                                     {4, 8}, {3, 9}, {4, 13}, sink});
    mesh.jump(decoy, {4, 8}, decoy_arrival);
    constexpr std::array corridor{Coord{10, 4}, Coord{10, 5}, Coord{9, 5}, Coord{8, 5},
                                  Coord{8, 4}, Coord{9, 4}};
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(source, corridor.front(), output_local, lane_dst + lane, lane, true);
        for (size_t index = 1; index < corridor.size(); ++index)
            for (int previous = 0; previous < lanes; ++previous)
                mesh.jump(corridor[index - 1], corridor[index], lane_dst + previous, lane_dst + lane, lane);
        mesh.jump(corridor.back(), decoy, lane_dst + lane, decoy_arrival);
    }
    constexpr Coord alternate{10, 15};
    mesh.packable(alternate);
    mesh.line({alternate, sink}, output_local, input_local, 1);
    mesh.finalize();

    std::string reason;
    require(mesh.router.routeWithDriverMoving(task, nullptr, &reason), reason);
    require(task.from->coord == source && task.to->coord == sink,
            "a near-driver Forward join consumed the wider placed probe");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Preserve work for the legal wider Takeoff after a costly direction switch at another arrival.
// Called by runRoutingEngineRegression() for 8.44_moving_limits_nearby_takeoff_attempts.
// The corridor's lanes provide distinct JUMPs for the near-driver proof.

} // namespace routing_engines
