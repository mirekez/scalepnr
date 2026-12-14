#include "Mesh.h"

namespace routing_engines
{

void case758()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(44, 16);
    constexpr Coord driver{4, 8}, first_branch{6, 8}, next_branch{22, 8};
    constexpr Coord sibling{23, 7}, old_sink{24, 8}, new_sink{31, 12};
    constexpr int first_lane = 80, track_a = 90, track_b = 91;
    auto task = connection(mesh, driver, old_sink);
    task.fanout = true;
    task.from->outline.fixed = true;
    mesh.packable(new_sink);
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*task.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*task.net, *task.from, other);
    const auto trunk = mesh.line({driver, first_branch, next_branch, sibling});
    const auto expected = mesh.line({driver, first_branch, next_branch,
        {22, 9}, {23, 9}, {24, 9}, {25, 9}, {26, 9}, {27, 9}, {27, 10},
        {28, 11}, {29, 12}, {30, 12}, new_sink});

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
    require(work(Engine::moving_destination) - before <= 4 * full_search_states_per_hop + 120,
            "the fixed sink retrace deepened the first branch before checking the later branch");
    require(task.from->coord == driver && task.to->coord == new_sink && router.routeTaskIsComplete(task),
            "Moving did not route the selected fixed sink from the later retained branch");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(trunk_task), trunk);
    mesh.audit();
}
// Complete open placement and fixed retrace while giving each retained branch initial work.
// Called by runRoutingEngineRegression() for 7.58_moving_shares_work_during_fixed_sink_retrace.

} // namespace routing_engines
