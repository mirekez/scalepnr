#include "Mesh.h"

#include <array>

namespace routing_engines
{

void case816()
{
    using namespace fpga;
    Mesh mesh(30, 12);
    constexpr Coord source{4, 3}, sink{24, 9};
    constexpr int decoy_a = 90, decoy_b = 91;
    auto task = connection(mesh, source, sink);
    const Route expected = mesh.line({source, {4, 4}, {10, 5}, {16, 6}, {22, 7}, sink});

    constexpr std::array corridor{
        Coord{5, 3}, Coord{6, 3}, Coord{7, 3}, Coord{8, 3}, Coord{9, 3},
        Coord{10, 3}, Coord{11, 3}, Coord{12, 3}, Coord{13, 3}, Coord{14, 3},
        Coord{15, 3}, Coord{16, 3}, Coord{17, 3}, Coord{18, 3}, Coord{19, 3},
        Coord{20, 3}, Coord{21, 3}, Coord{22, 3}, Coord{23, 3}, Coord{24, 3},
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
    require(pnr::route_detail::traceMovingConnection(router, task),
            "one first landing consumed the entire placed Takeoff allowance");
    require(work(Engine::moving_destination) - before <=
                pnr::route_detail::full_search_states_per_hop + 30,
            "Moving Trunks spent more than one landing's allowance before the usable Takeoff");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Require a later Takeoff to get search work after the first landing opens a large component.
// Called by runRoutingEngineRegression() for 8.16_moving_trunks_try_takeoff_after_expensive_landing.
// Two physical lanes at each corridor hop make distinct paths at the same angles.

} // namespace routing_engines
