#include "Mesh.h"

#include <array>

namespace routing_engines
{

void case856()
{
    using namespace fpga;
    Mesh mesh(12, 12);
    constexpr Coord original_driver{8, 1}, new_driver{4, 8}, approach{4, 9}, sink{5, 9};
    constexpr Coord incumbent_driver{3, 9};
    constexpr std::array corridor{Coord{7, 2}, Coord{7, 3}, Coord{7, 4}, Coord{7, 5},
        Coord{7, 6}, Coord{7, 7}, Coord{7, 8}, Coord{6, 8}, Coord{6, 9}};
    constexpr int decoy_arrival = 27, short_arrival = 68, shared_joint = 63;
    constexpr int incumbent_arrival = 69, incumbent_bypass = 71;
    constexpr int lanes = 8, first_lane_dst = 80;
    auto task = connection(mesh, original_driver, sink);
    task.to->outline.fixed = true;
    mesh.packable(new_driver);

    for (size_t i = 1; i < corridor.size(); ++i)
        for (int previous = 0; previous < lanes; ++previous)
            for (int lane = 0; lane < lanes; ++lane)
                mesh.jump(corridor[i - 1], corridor[i], first_lane_dst + previous, first_lane_dst + lane, lane);
    for (int lane = 0; lane < lanes; ++lane)
        mesh.jump(corridor.back(), sink, first_lane_dst + lane, decoy_arrival);
    mesh.arc(sink, CB_NODE_DST, decoy_arrival, CB_NODE_JOINT, shared_joint);

    Route requested{mesh.pin(new_driver, output_local, true),
                    mesh.jump(new_driver, approach, output_local, landing_node, 0, true),
                    mesh.jump(approach, sink, landing_node, short_arrival)};
    mesh.ground(requested, sink, short_arrival, input_local, shared_joint);

    auto &driver = mesh.cell(incumbent_driver, "occupying_driver", {{"O", true}});
    auto &load = mesh.cell(sink, "occupied_input", {{"I1", false}}, false);
    auto &net = mesh.net(driver, "O", load, "I1", "occupying_net");
    const auto incumbent = mesh.task(net, driver, load, "I1");
    Route original{mesh.pin(incumbent_driver, output_local, true),
                   mesh.jump(incumbent_driver, sink, output_local, incumbent_arrival, 0, true)};
    mesh.ground(original, sink, incumbent_arrival, secondary_local, shared_joint);
    Route bypass{original.front(),
                 mesh.jump(incumbent_driver, sink, output_local, incumbent_bypass, 1, true)};
    mesh.ground(bypass, sink, incumbent_bypass, secondary_local);
    mesh.store(incumbent, original);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = router.route_preemption_enabled = true;
    const auto before = work(Engine::moving_trunk);
    std::string reason;
    require(router.routeWithDriverMoving(task, nullptr, &reason), reason);
    const auto expanded = work(Engine::moving_trunk) - before;
    require(expanded < pnr::route_detail::full_search_states_per_hop + 128,
            "Moving used " + std::to_string(expanded) + " reverse states to select and validate the driver");
    require(task.from->coord == new_driver && task.to->coord == sink,
            "Moving bypassed the expected driver placement or moved the sink");
    expectPath(mesh.route(task), requested);
    expectPath(mesh.route(incumbent), bypass);
    require(router.route_stats.preempt_success == 1 && router.pending_route_todo.empty(),
            "Moving left an open incumbent or deferred work");
    mesh.audit();
}
// Test that an occupied Grounding with a short Takeoff can beat a dead corridor.
// Called by runRoutingEngineRegression() for 8.56_moving_checks_short_occupied_grounding_placements.

} // namespace routing_engines
