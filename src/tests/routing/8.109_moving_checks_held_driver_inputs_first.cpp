#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
void case8109()
{
    Mesh mesh;
    const Coord first{1, 3}, held{1, 7}, sink{7, 3}, isolated{6, 5};
    auto &ordinary = mesh.cell(first, "ordinary", {{"O", true}}, true);
    auto &active = mesh.cell(held, "active", {{"O", true}}, true);
    auto &moved = mesh.cell(sink, "moved", {{"I0", false}, {"I1", false}}, true);
    auto &signal = mesh.net(ordinary, "O", moved, "I0", "ordinary_input");
    auto &feedback = mesh.net(active, "O", moved, "I1", "held_input");
    auto first_input = mesh.task(signal, ordinary, moved);
    auto held_input = mesh.task(feedback, active, moved, "I1");

    // Both pins have independent Groundings, but only I0 has a path from its driver.
    mesh.line({first, {4, 3}, sink});
    constexpr int isolated_dst = landing_node + 1;
    mesh.jump(isolated, sink, output_local, isolated_dst, 1, true);
    mesh.arc(sink, fpga::CB_NODE_DST, isolated_dst, fpga::CB_NODE_LOCAL, secondary_local);
    mesh.finalize();
    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.moving_input_cells.insert(&active);
    router.moving_input_cells.insert(&moved);
    startMovingStageTimers(router);
    std::vector inputs{first_input, held_input};
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    require(!router.moveInputSources(inputs, &reason, failure, true, {}),
            "the isolated driver cannot reach I1");
    require(failure.task && failure.task->from == &active && failure.task->to_port == "I1",
            "expected the failure at the held input, got " + reason);
    require(!router.routeTaskIsComplete(first_input),
            "routed I0 before rejecting a placement unreachable from the active driver");
}
// Reject a new placement blocked at a held driver before routing an unrelated input.
// Called by runRoutingEngineRegression() for 8.109_moving_checks_held_driver_inputs_first.
} // namespace routing_engines
