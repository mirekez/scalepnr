#include "Mesh.h"

#include <array>

namespace routing_engines
{

void case514()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord driver{1, 4}, approach{5, 4}, sink{8, 4};
    constexpr int retained = 34, distant_arrival = 30, lane_dst = 80, lanes = 8;
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &sibling = mesh.cell(sink, "sibling", {{"I1", false}});
    mesh.net(*request.from, "O", sibling, "I1", "request");
    const auto stable = mesh.task(*request.net, *request.from, sibling, "I1");
    Route trunk{mesh.pin(driver, output_local, true),
                mesh.jump(driver, sink, output_local, retained, 0, true)};
    mesh.ground(trunk, sink, retained, secondary_local);
    mesh.jump(sink, {8, 3}, retained);
    const auto alternative = mesh.line({driver, approach, sink});

    constexpr std::array corridor{Coord{5, 7}, Coord{6, 7}, Coord{7, 7}, Coord{8, 7},
        Coord{9, 7}, Coord{9, 6}, Coord{9, 5}, Coord{9, 4}};
    for (size_t step = 1; step < corridor.size(); ++step)
        for (int lane = 0; lane < lanes; ++lane)
        {
            const auto exit = mesh.jump(corridor[step - 1], corridor[step], lane_dst, lane_dst + lane, lane);
            for (int in = 1; in < lanes; ++in)
                mesh.arc(corridor[step - 1], CB_NODE_DST, lane_dst + in, CB_NODE_SRC, exit.jump);
        }
    const auto exit = mesh.jump(corridor.back(), sink, lane_dst, distant_arrival);
    for (int in = 1; in < lanes; ++in)
        mesh.arc(corridor.back(), CB_NODE_DST, lane_dst + in, CB_NODE_SRC, exit.jump);
    mesh.arc(sink, CB_NODE_DST, distant_arrival, CB_NODE_LOCAL, input_local);
    mesh.finalize();
    mesh.store(stable, trunk);

    auto &router = mesh.router;
    router.fanout_stage = router.fanout_preemption_enabled = router.route_preemption_enabled = true;
    router.route_progress_stage = FANOUT_STAGE_INDEX;
    router.complete_routes_only = true;
    const auto before = work(Engine::backward_join);
    require(router.routeNetTask(request, 0), "the placed Fanout missed the free driver route");
    require(work(Engine::backward_join) - before < 4000,
            "the first retained branch took the Grounding work before the next branch could try");
    expectPath(mesh.route(request), alternative);
    expectPath(mesh.route(stable), trunk);
    mesh.audit();
}
// Share placed Fanout Grounding across the unsuccessful retained branch and the free driver Takeoff.
// Called by runRoutingEngineRegression() for 5.14_fanout_shares_grounding_work_between_branches.

} // namespace routing_engines
