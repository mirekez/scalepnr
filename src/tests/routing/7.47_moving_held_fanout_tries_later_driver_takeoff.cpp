#include "Mesh.h"

#include <array>

namespace routing_engines
{

void case747()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(30, 12);
    constexpr Coord source{4, 3}, sibling{4, 1}, sink{24, 9};
    constexpr int decoy_a = 90, decoy_b = 91;
    auto task = connection(mesh, source, sink);
    task.fanout = true;
    task.from->outline.fixed = task.to->outline.fixed = true;
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*task.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*task.net, *task.from, other);
    const auto trunk = mesh.line({source, sibling});
    const auto expected = mesh.line({source, {4, 4}, {10, 5}, {16, 6}, {22, 7}, sink});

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
    mesh.store(trunk_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    const auto before = work(Engine::moving_destination);
    require(traceMovingConnection(router, task, true, MovingForwardProbe::protected_endpoint),
            "the first driver landing exhausted the placed search for a held Fanout sink");
    require(work(Engine::moving_destination) - before <= full_search_states_per_hop + 40,
            "Moving destinations spent more than one landing's allowance before the usable Takeoff");
    require(task.from->coord == source && task.to->coord == sink,
            "the wire search changed a fixed placement");
    expectPath(mesh.route(trunk_task), trunk);
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Give the next driver Takeoff work when a held Fanout sink has a large dead first landing.
// Called by runRoutingEngineRegression() for 7.47_moving_held_fanout_tries_later_driver_takeoff.
// Two physical lanes per Tile create different paths at the same angle.

} // namespace routing_engines
