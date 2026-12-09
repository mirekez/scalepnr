#include "Mesh.h"

#include <array>
#include <format>

namespace routing_engines
{

void case516()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(18, 18);
    constexpr Coord driver{1, 4}, sink{8, 4}, stable_sink{8, 6};
    constexpr Coord other_driver{9, 6}, other_sink{10, 5};
    constexpr int occupied_joint = 50, foreign_arrival = 150, decoy_arrival = 120;
    constexpr int lane_dst = 80, lanes = 12;

    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &sibling = mesh.cell(stable_sink, "stable_sink", {{"I0", false}});
    mesh.net(*request.from, "O", sibling, "I0", "request");
    const auto stable = mesh.task(*request.net, *request.from, sibling);
    constexpr std::array retained{Coord{3, 4}, Coord{4, 4}, Coord{5, 4}, Coord{6, 4},
        Coord{7, 4}, Coord{7, 3}, Coord{6, 3}, Coord{5, 3}, Coord{4, 3}, Coord{4, 2},
        Coord{5, 2}, Coord{6, 2}, Coord{7, 2}, Coord{8, 2}, Coord{9, 2}, Coord{10, 2},
        Coord{10, 3}, Coord{10, 4}, Coord{10, 6}};
    Route trunk{mesh.pin(driver, output_local, true),
                mesh.jump(driver, retained.front(), output_local, landing_node, 0, true)};
    for (size_t tile = 1; tile < retained.size(); ++tile)
        trunk.push_back(mesh.jump(retained[tile - 1], retained[tile], landing_node));
    trunk.push_back(mesh.jump(retained.back(), stable_sink, landing_node));
    mesh.ground(trunk, stable_sink, landing_node);
    for (const auto branch : retained)
        mesh.jump(branch, {branch.x, branch.y - 1}, landing_node, landing_node, 4);

    const auto foreign = connection(mesh, other_driver, other_sink);
    Route original{mesh.pin(other_driver, output_local, true),
                   mesh.jump(other_driver, sink, output_local, foreign_arrival, 2, true),
                   mesh.jump(sink, other_sink, foreign_arrival, landing_node, 2, false, occupied_joint)};
    mesh.ground(original, other_sink, landing_node);

    constexpr std::array corridor{Coord{5, 7}, Coord{6, 7}, Coord{7, 7}, Coord{8, 7},
        Coord{9, 7}, Coord{9, 5}, Coord{9, 4}, Coord{9, 3}};
    for (size_t step = 1; step < corridor.size(); ++step)
        for (int lane = 0; lane < lanes; ++lane)
        {
            const auto exit = mesh.jump(corridor[step - 1], corridor[step], lane_dst, lane_dst + lane, lane);
            for (int input = 1; input < lanes; ++input)
                mesh.arc(corridor[step - 1], CB_NODE_DST, lane_dst + input, CB_NODE_SRC, exit.jump);
        }
    const auto ingress = mesh.jump(corridor.back(), sink, lane_dst, decoy_arrival);
    for (int input = 1; input < lanes; ++input)
        mesh.arc(corridor.back(), CB_NODE_DST, lane_dst + input, CB_NODE_SRC, ingress.jump);
    mesh.arc(sink, CB_NODE_DST, decoy_arrival, CB_NODE_JOINT, occupied_joint);
    mesh.arc(sink, CB_NODE_JOINT, occupied_joint, CB_NODE_LOCAL, input_local);

    // This free ingress leads into a long component outside every branch's overshoot bounds.
    constexpr int free_arrival = 190, first_joint = 100, joints = 96;
    const Coord relay{8, 9};
    mesh.jump(relay, sink, free_arrival, free_arrival);
    mesh.arc(sink, CB_NODE_DST, free_arrival, CB_NODE_LOCAL, input_local);
    Coord next = relay;
    for (int y = 13; y <= 17; ++y)
        for (int column = 0; column < 12; ++column)
        {
            const Coord at{y % 2 ? 4 + column : 15 - column, y};
            const auto exit = mesh.jump(at, next, free_arrival, free_arrival);
            for (int joint = first_joint; joint < first_joint + joints; ++joint)
            {
                mesh.arc(at, CB_NODE_DST, free_arrival, CB_NODE_JOINT, joint);
                mesh.arc(at, CB_NODE_JOINT, joint, CB_NODE_SRC, exit.jump);
            }
            next = at;
        }
    mesh.finalize();
    mesh.store(stable, trunk);
    mesh.store(foreign, original);

    auto &router = mesh.router;
    router.fanout_stage = router.fanout_preemption_enabled = router.route_preemption_enabled = true;
    router.route_progress_stage = FANOUT_STAGE_INDEX;
    router.complete_routes_only = true;
    const auto before = work(Engine::backward_join);
    require(!router.routeFanoutTask(request, 0), "the disconnected input accepted a route");
    const auto expanded = work(Engine::backward_join) - before;
    require(expanded > 1 && expanded <= 2 * initial_moving_placement_states,
            std::format("disconnected Fanout used {} Grounding states", expanded));
    require(!router.route_stage_failed && !router.routeTaskIsComplete(request),
            "the placed attempt should finish without a route or a hard stage failure");
    expectPath(mesh.route(stable), trunk);
    expectPath(mesh.route(foreign), original);
    mesh.audit();
}
// Check that a disconnected movable sink leaves work for Moving and preserves both live routes.
// Called by runRoutingEngineRegression() for 5.16_fanout_bounds_work_at_disconnected_sink.

} // namespace routing_engines
