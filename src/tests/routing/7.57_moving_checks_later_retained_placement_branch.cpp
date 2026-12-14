#include "Mesh.h"

namespace routing_engines
{

void case757()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(44, 16);
    constexpr Coord driver{4, 8}, first_branch{6, 8}, next_branch{22, 8};
    constexpr Coord sibling{23, 7}, old_sink{24, 8}, new_sink{24, 12};
    constexpr int first_lane = 80, track_a = 90, track_b = 91;
    auto task = connection(mesh, driver, old_sink);
    task.fanout = true;
    task.from->outline.fixed = true;
    mesh.packable(new_sink);
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*task.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*task.net, *task.from, other);
    const auto trunk = mesh.line({driver, first_branch, next_branch, sibling});
    const auto expected = mesh.line({driver, first_branch, next_branch, {22, 10}, {23, 11}, new_sink});

    constexpr Coord entrance{7, 8}, corridor_end{42, 8};
    for (int lane = 0; lane < 8; ++lane)
    {
        const int arrival = first_lane + lane;
        mesh.jump(first_branch, entrance, landing_node, arrival, lane);
        mesh.jump(entrance, {8, 8}, arrival, track_a);
        mesh.jump(entrance, {8, 8}, arrival, track_b, 1);
    }
    for (int x = 8; x < corridor_end.x; ++x)
        for (int arrival : {track_a, track_b})
        {
            mesh.jump({x, 8}, {x + 1, 8}, arrival, track_a);
            mesh.jump({x, 8}, {x + 1, 8}, arrival, track_b, 1);
        }
    mesh.arc(corridor_end, CB_NODE_DST, track_a, CB_NODE_LOCAL, 181);
    mesh.arc(corridor_end, CB_NODE_DST, track_b, CB_NODE_LOCAL, 182);
    mesh.finalize();
    mesh.store(trunk_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    const auto before = work(Engine::moving_destination);
    std::string reason;
    const bool complete = router.moveSinkAndReconnect(task, nullptr, &task, &reason);
    require(complete, reason);
    require(work(Engine::moving_destination) - before <= 2 * full_search_states_per_hop + 120,
            "the first retained branch consumed the initial placement work for the later branch");
    require(task.from->coord == driver && task.to->coord == new_sink && router.routeTaskIsComplete(task),
            "Moving did not reach a packable sink from the later retained branch");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(trunk_task), trunk);
    mesh.audit();
}
// Reach a legal Moving placement from the second retained branch within the first work allowance.
// Called by runRoutingEngineRegression() for 7.57_moving_checks_later_retained_placement_branch.

} // namespace routing_engines
