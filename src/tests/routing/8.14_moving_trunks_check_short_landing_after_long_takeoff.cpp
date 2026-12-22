#include "Mesh.h"
#include "MovingLimits.h"

#include <array>

namespace routing_engines
{

void case814()
{
    using namespace fpga;
    Mesh mesh(16, 18);
    constexpr Coord source{3, 4}, sink{3, 6}, anchor{13, 4}, turn{13, 6};
    constexpr int decoy_a = 90, decoy_b = 91, relay_local = 180;
    auto task = connection(mesh, source, sink);
    Route expected{mesh.jump(source, anchor, output_local, anchor_node, 0, true),
                   mesh.jump(anchor, turn, anchor_node),
                   mesh.jump(turn, sink, anchor_node)};
    mesh.arc(sink, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, relay_local);
    mesh.arc(sink, CB_NODE_LOCAL, relay_local, CB_NODE_LOCAL, input_local);
    expected.push_back(mesh.pin(sink, input_local, false));

    constexpr std::array corridor{
        Coord{3, 5}, Coord{3, 6}, Coord{3, 7}, Coord{3, 8}, Coord{3, 9},
        Coord{3, 10}, Coord{3, 11}, Coord{3, 12}, Coord{3, 13}, Coord{3, 14},
        Coord{4, 14}, Coord{5, 14}, Coord{6, 14}, Coord{7, 14},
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
            "Moving Trunks missed the long Takeoff with a two-JUMP Landing");
    // The final LOCAL adds one level, requiring the next depth pass.
    require(work(Engine::moving_destination) - before <= 16,
            "Moving Trunks explored the corridor before checking the long Takeoff");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Verify that a long first JUMP can join two more JUMPs before a nearby route goes deep.
// Called by runRoutingEngineRegression() for 8.14_moving_trunks_check_short_landing_after_long_takeoff.
// Each decoy edge creates independently selectable anchors on the branching corridor.

} // namespace routing_engines
