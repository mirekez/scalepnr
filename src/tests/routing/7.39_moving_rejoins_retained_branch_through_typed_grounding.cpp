#include "Mesh.h"

#include <array>

namespace routing_engines
{

void case739()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{0, 4}, branch{2, 4}, sibling{2, 2}, sink{9, 4};
    constexpr int first_joint = 36, relay_local = 70, second_joint = 37;
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    request.from->outline.fixed = request.to->outline.fixed = true;
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, branch, sibling});
    Route expected{trunk[0], trunk[1],
                   mesh.jump(branch, {2, 3}, landing_node),
                   mesh.jump({2, 3}, {8, 3}, landing_node),
                   mesh.jump({8, 3}, sink, landing_node),
                   mesh.pin(sink, input_local, false)};
    mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_JOINT, first_joint);
    mesh.arc(sink, CB_NODE_JOINT, first_joint, CB_NODE_LOCAL, relay_local);
    mesh.arc(sink, CB_NODE_LOCAL, relay_local, CB_NODE_JOINT, second_joint);
    mesh.arc(sink, CB_NODE_JOINT, second_joint, CB_NODE_LOCAL, input_local);

    constexpr std::array corridor{
        Coord{3, 4}, Coord{4, 4}, Coord{5, 4}, Coord{6, 4}, Coord{7, 4},
        Coord{7, 5}, Coord{6, 5}, Coord{5, 5}, Coord{4, 5}, Coord{3, 5},
        Coord{3, 6}, Coord{4, 6}, Coord{5, 6}, Coord{6, 6}, Coord{7, 6},
        Coord{7, 7}, Coord{6, 7}, Coord{5, 7},
    };
    constexpr int alternate_landing = 33;
    mesh.jump(branch, corridor.front(), landing_node);
    mesh.jump(branch, corridor.front(), landing_node, alternate_landing, 1);
    for (size_t index = 1; index < corridor.size(); ++index)
        for (int dst : {landing_node, alternate_landing})
        {
            mesh.jump(corridor[index - 1], corridor[index], dst);
            mesh.jump(corridor[index - 1], corridor[index], dst, alternate_landing, 1);
        }
    mesh.finalize();
    mesh.store(trunk_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    const auto before = work(Engine::moving_destination);
    require(pnr::route_detail::traceMovingConnection(router, request),
            "the Fanout could not join its retained branch through typed Grounding");
    require(work(Engine::moving_destination) - before < 100,
            "the placed proof explored the disconnected corridor before checking Grounding");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(trunk_task), trunk);
    auto &tile = mesh.tile(sink);
    require(tile.cb.joint_busy.nodes.testBit(first_joint) &&
                tile.cb.local_busy.nodes.testBit(relay_local) &&
                tile.cb.joint_busy.nodes.testBit(second_joint) && tile.isPinNodeLeased(input_local),
            "the typed Grounding did not claim every intermediate node and the input LOCAL");
    require(router.route_stats.preempt_success == 0, "the free proof cut an existing route");
    mesh.audit();
}
// Rejoin a retained Fanout through a Grounding that has no compact terminal entry.
// Called by runRoutingEngineRegression() for 7.39_moving_rejoins_retained_branch_through_typed_grounding.
// The two-lane corridor models many distinct forward choices that cannot reach the sink.

} // namespace routing_engines
