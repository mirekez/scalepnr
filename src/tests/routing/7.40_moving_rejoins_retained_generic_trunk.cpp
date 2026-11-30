#include "Mesh.h"

#include <array>

namespace routing_engines
{

void case740()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{0, 4}, branch{2, 4}, old_tip{2, 2}, sink{9, 4};
    constexpr int first_joint = 36, second_joint = 37;
    auto request = connection(mesh, driver, sink);
    request.from->outline.fixed = request.to->outline.fixed = true;
    const Route prefix{mesh.pin(driver, output_local, true),
                       mesh.jump(driver, branch, output_local, landing_node, 0, true),
                       mesh.jump(branch, old_tip, landing_node, landing_node, 2)};
    Route expected{prefix[0], prefix[1], mesh.jump(branch, {2, 3}, landing_node),
                   mesh.jump({2, 3}, {8, 3}, landing_node),
                   mesh.jump({8, 3}, sink, landing_node),
                   mesh.pin(sink, input_local, false)};
    mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_JOINT, first_joint);
    mesh.arc(sink, CB_NODE_JOINT, first_joint, CB_NODE_JOINT, second_joint);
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
    const auto binding = mesh.store(request, prefix);
    // The stopped trace retains the last arrival with the original binding.
    mesh.tile(old_tip).cb.dst_busy.jump.setBit(landing_node);
    require(!mesh.router.routeTaskIsComplete(request), "fixture did not retain an incomplete trunk");
    require(mesh.tile(branch).cb.dst_busy.jump.testBit(landing_node), "prefix lacks its branch lease");
    mesh.audit();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    const auto before = work(Engine::moving_destination);
    require(pnr::route_detail::traceMovingConnection(router, request),
            "the Generic trunk could not resume from its retained prefix");
    require(work(Engine::moving_destination) - before < 100,
            "the placed proof explored the disconnected corridor before checking Grounding");
    expectPath(mesh.route(request), expected);
    require(mesh.router.routeTaskIsComplete(request) &&
                request.net->routes.size() == binding + 1,
            "resuming the trunk did not complete the original binding");
    auto &tile = mesh.tile(sink);
    require(tile.cb.joint_busy.jump.testBit(first_joint) &&
                tile.cb.joint_busy.jump.testBit(second_joint) && tile.isPinNodeLeased(input_local),
            "Grounding did not claim both JOINTs and the input LOCAL");
    require(!mesh.tile(old_tip).cb.dst_busy.jump.testBit(landing_node) &&
                !mesh.tile(branch).cb.src_busy.jump.testBit(prefix.back().jump),
            "the replaced tip retained one of its old leases");
    require(router.route_stats.preempt_success == 0, "the free proof cut an existing route");
    mesh.audit();
}
// Complete an incomplete Generic trunk through Grounding at its placed sink.
// Called by runRoutingEngineRegression() for 7.40_moving_rejoins_retained_generic_trunk.
// The two-lane corridor models many distinct forward choices that cannot reach the sink.

} // namespace routing_engines
