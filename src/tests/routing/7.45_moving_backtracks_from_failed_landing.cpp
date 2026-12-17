#include "Mesh.h"

#include <array>

namespace routing_engines
{

void case745()
{
    using namespace fpga;
    Mesh mesh(18, 10);
    constexpr Coord source{1, 4}, fork{2, 4}, sibling{2, 2}, rejected{10, 4},
        relay{11, 4}, sink{15, 4};
    auto task = connection(mesh, source, sink);
    task.fanout = true;
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*task.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*task.net, *task.from, other);
    const auto trunk = mesh.line({source, fork, sibling});
    const auto first = mesh.jump(fork, rejected, anchor_node, anchor_node, 0);
    Route expected{trunk[0], trunk[1], mesh.jump(fork, relay, anchor_node, anchor_node, 2),
                   mesh.jump(relay, sink, anchor_node)};
    mesh.ground(expected, sink, anchor_node);
    auto &crossbar = *mesh.tile(fork).cb_type;
    const int relay_src = expected[2].jump;
    const auto relay_anchor = crossbar.dst_by_src.get(relay_src).front();
    crossbar.dst_by_src[first.jump].push_back(relay_anchor);
    crossbar.dst_src[anchor_node].nodes.clearBit(relay_src);
    expected[2].jump = expected[2].route_jump = first.jump;

    constexpr std::array corridor{
        rejected, Coord{10, 3}, Coord{10, 2}, Coord{10, 1}, Coord{9, 1},
        Coord{9, 2}, Coord{9, 3}, Coord{9, 4}, Coord{9, 5}, Coord{10, 5},
        Coord{10, 6}, Coord{11, 6}, Coord{12, 6}, Coord{12, 7},
    };
    constexpr int alternate_anchor = 33;
    for (size_t i = 1; i < corridor.size(); ++i)
        for (int entry : {anchor_node, alternate_anchor})
        {
            mesh.jump(corridor[i - 1], corridor[i], entry, anchor_node);
            mesh.jump(corridor[i - 1], corridor[i], entry, alternate_anchor, 1);
        }
    mesh.arc(corridor.back(), CB_NODE_DST, anchor_node, CB_NODE_LOCAL, 180);
    mesh.arc(corridor.back(), CB_NODE_DST, alternate_anchor, CB_NODE_LOCAL, 181);
    mesh.finalize();
    mesh.store(trunk_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    const auto before = work(Engine::moving_destination);
    require(pnr::route_detail::traceMovingConnection(router, task),
            "Moving lost the later Landing approach");
    require(work(Engine::moving_destination) - before <= 20,
            "Moving followed the branching corridor after Landing failed");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(trunk_task), trunk);
    mesh.audit();
}
// Verify that a failed placed Landing returns to the next approach before searching a detour.
// Called by runRoutingEngineRegression() for 7.45_moving_backtracks_from_failed_landing.

} // namespace routing_engines
