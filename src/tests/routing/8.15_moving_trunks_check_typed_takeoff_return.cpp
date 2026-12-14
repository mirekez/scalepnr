#include "Mesh.h"
#include "MovingLimits.h"

#include <algorithm>
#include <array>

namespace routing_engines
{

void case815()
{
    using namespace fpga;
    Mesh mesh(16, 17);
    constexpr Coord source{9, 9}, relay{9, 3}, sink{6, 9};
    constexpr int return_dst = 99, relay_local = 196, decoy_a = 90, decoy_b = 91;
    auto task = connection(mesh, source, sink);
    Route expected{mesh.jump(source, relay, output_local, landing_node, 0, true)};
    mesh.arc(relay, CB_NODE_DST, landing_node, CB_NODE_LOCAL, relay_local);
    expected.push_back(mesh.jump(relay, source, relay_local, return_dst, 0, true));
    expected.push_back(mesh.jump(source, sink, return_dst));
    mesh.ground(expected, sink, landing_node, input_local, 24);

    constexpr std::array corridor{
        Coord{8, 9}, Coord{7, 9}, Coord{6, 9}, Coord{5, 9}, Coord{4, 9},
        Coord{3, 9}, Coord{3, 8}, Coord{3, 7}, Coord{3, 6}, Coord{3, 5},
        Coord{3, 4}, Coord{2, 4}, Coord{2, 3}, Coord{2, 2},
    };
    mesh.jump(source, corridor.front(), output_local, decoy_a, 0, true);
    for (size_t i = 1; i < corridor.size(); ++i)
        for (int entry : {decoy_a, decoy_b})
        {
            mesh.jump(corridor[i - 1], corridor[i], entry, decoy_a);
            mesh.jump(corridor[i - 1], corridor[i], entry, decoy_b, 1);
        }
    mesh.arc(corridor.back(), CB_NODE_DST, decoy_a, CB_NODE_LOCAL, 181);
    mesh.arc(corridor.back(), CB_NODE_DST, decoy_b, CB_NODE_LOCAL, 182);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
    const auto before = work(Engine::moving_destination);
    require(tracePlacedMovingFixture(router, task),
            "Moving Trunks missed a LOCAL bridge that returns to the driver Tile");
    require(work(Engine::moving_destination) - before <= 20,
            "Moving Trunks followed the corridor before checking the typed return");
    const auto &route = mesh.route(task);
    expectPath(route, expected);
    require(std::ranges::any_of(route, [&](const Wire &wire)
            {
                return wire.type == Wire::WIRE_ROUTE_EDGE && wire.from == relay &&
                    wire.from_node_type == CB_NODE_DST && wire.from_node == landing_node &&
                    wire.to_node_type == CB_NODE_LOCAL && wire.to_node == relay_local;
            }), "Moving Trunks omitted the exact LOCAL bridge");
    mesh.audit();
}
// Verify a real LOCAL relay and a second visit to the driver Tile after a long first JUMP.
// Called by runRoutingEngineRegression() for 8.15_moving_trunks_check_typed_takeoff_return.

} // namespace routing_engines
