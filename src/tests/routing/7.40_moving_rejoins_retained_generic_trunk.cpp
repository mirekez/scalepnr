#include "Mesh.h"

#include <array>

namespace routing_engines
{
namespace
{

void checkRetainedGenericTrunk(size_t stage)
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
    mesh.tile(old_tip).cb.dst_busy.nodes.setBit(landing_node);
    require(!mesh.router.routeTaskIsComplete(request), "fixture did not retain an incomplete trunk");
    require(mesh.tile(branch).cb.dst_busy.nodes.testBit(landing_node), "prefix lacks its branch lease");
    mesh.audit();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = stage;
    const auto before = work(Engine::moving_destination);
    const bool complete = pnr::route_detail::traceMovingConnection(router, request);
    if (stage == pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX)
    {
        require(!complete && !router.routeTaskIsComplete(request),
                "recursive Moving destinations changed the Generic trunk's search order");
        require(mesh.tile(old_tip).cb.dst_busy.nodes.testBit(landing_node),
                "the unsuccessful trace lost the original tip's lease");
        mesh.audit();
        return;
    }

    require(complete, "the Generic trunk could not resume from its retained prefix");
    require(work(Engine::moving_destination) - before < 100,
            "the placed proof explored the disconnected corridor before checking Grounding");
    expectPath(mesh.route(request), expected);
    require(mesh.router.routeTaskIsComplete(request) &&
                request.net->routes.size() == binding + 1,
            "resuming the trunk did not complete the original binding");
    auto &tile = mesh.tile(sink);
    require(tile.cb.joint_busy.nodes.testBit(first_joint) &&
                tile.cb.joint_busy.nodes.testBit(second_joint) && tile.isPinNodeLeased(input_local),
            "Grounding did not claim both JOINTs and the input LOCAL");
    require(!mesh.tile(old_tip).cb.dst_busy.nodes.testBit(landing_node) &&
                !mesh.tile(branch).cb.src_busy.nodes.testBit(prefix.back().jump),
            "the replaced tip retained one of its old leases");
    require(router.route_stats.preempt_success == 0, "the free proof cut an existing route");
    mesh.audit();
}
// Compare the Generic Grounding path in each enclosing stage.
// Called by case740() for Moving Trunks and for nested Moving destinations.

} // namespace

void case740()
{
    checkRetainedGenericTrunk(pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX);
    checkRetainedGenericTrunk(pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX);
}
// Complete an incomplete Generic trunk through Grounding at its placed sink.
// Called by runRoutingEngineRegression() for 7.40_moving_rejoins_retained_generic_trunk.

} // namespace routing_engines
