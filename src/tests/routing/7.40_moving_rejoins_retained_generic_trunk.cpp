#include "Mesh.h"

#include <algorithm>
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
                       mesh.jump(driver, branch, output_local, anchor_node, 0, true),
                       mesh.jump(branch, old_tip, anchor_node, anchor_node, 2)};
    Route expected{prefix[0], prefix[1], mesh.jump(branch, {2, 3}, anchor_node),
                   mesh.jump({2, 3}, {8, 3}, anchor_node),
                   mesh.jump({8, 3}, sink, anchor_node),
                   mesh.pin(sink, input_local, false)};
    mesh.arc(sink, CB_NODE_DST, anchor_node, CB_NODE_JOINT, first_joint);
    mesh.arc(sink, CB_NODE_JOINT, first_joint, CB_NODE_JOINT, second_joint);
    mesh.arc(sink, CB_NODE_JOINT, second_joint, CB_NODE_LOCAL, input_local);

    constexpr std::array corridor{
        Coord{3, 4}, Coord{4, 4}, Coord{5, 4}, Coord{6, 4}, Coord{7, 4},
        Coord{7, 5}, Coord{6, 5}, Coord{5, 5}, Coord{4, 5}, Coord{3, 5},
        Coord{3, 6}, Coord{4, 6}, Coord{5, 6}, Coord{6, 6}, Coord{7, 6},
        Coord{7, 7}, Coord{6, 7}, Coord{5, 7},
    };
    constexpr int alternate_anchor = 33;
    mesh.jump(branch, corridor.front(), anchor_node);
    mesh.jump(branch, corridor.front(), anchor_node, alternate_anchor, 1);
    for (size_t index = 1; index < corridor.size(); ++index)
        for (int dst : {anchor_node, alternate_anchor})
        {
            mesh.jump(corridor[index - 1], corridor[index], dst);
            mesh.jump(corridor[index - 1], corridor[index], dst, alternate_anchor, 1);
        }
    mesh.finalize();
    const auto binding = mesh.store(request, prefix);
    // The stopped trace retains the last arrival with the original binding.
    mesh.tile(old_tip).cb.dst_busy.nodes.setBit(anchor_node);
    require(!mesh.router.routeTaskIsComplete(request), "fixture did not retain an incomplete trunk");
    require(mesh.tile(branch).cb.dst_busy.nodes.testBit(anchor_node), "prefix lacks its branch lease");
    mesh.audit();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = stage;
    const auto before = work(Engine::moving_destination);
    const bool complete = pnr::route_detail::traceMovingConnection(router, request);
    require(complete, "the Generic trunk could not resume from its retained prefix");
    if (stage == pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX)
        require(work(Engine::moving_destination) - before < 100,
                "the placed proof explored the disconnected corridor before checking Landing");
    expectPath(mesh.route(request), expected);
    require(mesh.route(request).front().type == fpga::Wire::WIRE_TILE_PIN &&
                mesh.tile(branch).cb.dst_busy.nodes.testBit(anchor_node),
            "resuming the same binding must keep its driver and lease the branch DST");
    require(mesh.router.routeTaskIsComplete(request) &&
                request.net->routes.size() == binding + 1,
            "resuming the trunk did not complete the original binding");
    auto &tile = mesh.tile(sink);
    require(tile.cb.joint_busy.nodes.testBit(first_joint) &&
                tile.cb.joint_busy.nodes.testBit(second_joint) && tile.isPinNodeLeased(input_local),
            "Landing did not claim both JOINTs and the input LOCAL");
    require(!mesh.tile(old_tip).cb.dst_busy.nodes.testBit(anchor_node) &&
                !mesh.tile(branch).cb.src_busy.nodes.testBit(prefix.back().jump),
            "the replaced tip retained one of its old leases");
    require(router.route_stats.preempt_success == 0, "the free proof cut an existing route");
    mesh.audit();
}
// Compare the Generic Landing path in each enclosing stage.
// Called by case740() for Moving Trunks and for nested Moving destinations.

// Ground from an earlier retained arrival before searching from the old tip.
// Called by case740() through the Moving Trunks input reconnection entry.
void checkLandingBeforeTipSearch()
{
    Mesh mesh;
    const Coord driver{1, 4}, junction{4, 4}, sink{7, 4}, old_tip{8, 4};
    auto task = connection(mesh, driver, sink);
    task.from->outline.fixed = task.to->outline.fixed = true;
    const Route prefix{mesh.pin(driver, output_local, true),
                       mesh.jump(driver, junction, output_local, anchor_node, 0, true),
                       mesh.jump(junction, sink, anchor_node),
                       mesh.jump(sink, old_tip, anchor_node)};
    Route expected(prefix.begin(), prefix.end() - 1);
    mesh.ground(expected, sink, anchor_node);
    constexpr int decoy_dst = 81;
    Route decoy{mesh.jump({8, 5}, sink, anchor_node, decoy_dst)};
    mesh.ground(decoy, sink, decoy_dst);
    mesh.finalize();
    mesh.store(task, prefix);
    mesh.tile(old_tip).cb.dst_busy.nodes.setBit(anchor_node);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
    const auto forward = work(Engine::trace_forward);
    const auto docking = work(Engine::backward_join);
    require(router.reconnectPlacedConnection(
                task, pnr::route_detail::MovingForwardProbe::before_endpoint_relocation),
            "the owned arrival did not Ground the moved input");
    require(work(Engine::trace_forward) == forward && work(Engine::backward_join) == docking,
            "the old tip started searching before the retained arrival could Ground");
    expectPath(mesh.route(task), expected);
    require(!mesh.tile(old_tip).cb.dst_busy.nodes.testBit(anchor_node),
            "Landing at an earlier arrival left the discarded tip leased");
    mesh.audit();
}

static void checkWiderTakeoffForRetainedInput()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord driver{9, 4}, sink{7, 3}, branch{8, 4}, old_tip{8, 6};
    auto input = connection(mesh, driver, sink);
    const Route prefix{mesh.pin(driver, output_local, true),
                       mesh.jump(driver, branch, output_local, anchor_node, 0, true),
                       mesh.jump(branch, old_tip, anchor_node)};
    const auto expected = mesh.line({driver, {9, 5}, {5, 5}, {0, 4}, {0, 3}, sink});

    constexpr int disconnected_dst = 90;
    mesh.jump({7, 2}, sink, 190, disconnected_dst, 6, true);
    mesh.arc(sink, CB_NODE_DST, disconnected_dst, CB_NODE_LOCAL, input_local);
    mesh.finalize();
    const auto binding = mesh.store(input, prefix);
    mesh.tile(old_tip).cb.dst_busy.nodes.setBit(anchor_node);
    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(input.to);
    require(router.reconnectPlacedConnection(input, MovingForwardProbe::before_endpoint_relocation),
            "the held input missed a free Takeoff through the wider corridor");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=source_backward ") && event.contains("wider_retry=true ") &&
            event.contains("success=true");
    }), "the held input skipped the free wider Backward proof");
    // Verify the available source joined after the ordinary bounds excluded its route.
    // Called by any_of() for the recorded Moving decisions.
    require(std::ranges::none_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("CONNECTION_BEGIN phase=source_exit ");
    }), "the held input tried the Forward Takeoff before the wider Backward proof");
    // Detect a Forward source trace before the free Takeoff proof.
    // Called by none_of() for the recorded Moving decisions.
    require(input.net->routes.size() == binding + 1 && router.route_stats.preempt_success == 0,
            "the wider Takeoff changed the binding or preempted another route");
    require(!mesh.tile(branch).cb.src_busy.nodes.testBit(prefix.back().jump),
            "the obsolete input prefix retained its final SRC lease");
    expectPath(mesh.route(input), expected);
    mesh.audit();
}
// Reconnect a held Generic input whose complete free route must depart its retained prefix.
// Called by case740() for a mapped driver within five Tiles of the sink.

} // namespace

void case740()
{
    checkRetainedGenericTrunk(pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX);
    checkRetainedGenericTrunk(pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX);
    checkLandingBeforeTipSearch();
    checkWiderTakeoffForRetainedInput();
}
// Complete an incomplete Generic trunk through Landing at its placed sink.
// Called by runRoutingEngineRegression() for 7.40_moving_rejoins_retained_generic_trunk.

} // namespace routing_engines
