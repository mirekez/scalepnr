#include "Mesh.h"

namespace routing_engines
{
namespace
{

// Route two packed inputs whose only shared JOINT is optional for the first input.
// Called by case85() for the compact and typed Grounding searches.
void checkGroundingReservations(bool compact)
{
    using namespace fpga;
    Mesh mesh;
    const Coord first_source{4, 3}, second_source{6, 3}, target{5, 4};
    auto &first_driver = mesh.cell(first_source, "first_driver", {{"O", true}});
    auto &second_driver = mesh.cell(second_source, "second_driver", {{"O", true}});
    auto &sink = mesh.cell(target, "packed_sink", {{"I0", false}, {"I1", false}}, true);
    first_driver.outline.fixed = second_driver.outline.fixed = sink.outline.fixed = true;
    auto &first_net = mesh.net(first_driver, "O", sink, "I0", "first_input");
    auto &second_net = mesh.net(second_driver, "O", sink, "I1", "second_input");
    auto first = mesh.task(first_net, first_driver, sink);
    auto second = mesh.task(second_net, second_driver, sink, "I1");
    auto &tile = mesh.tile(target);

    constexpr int shared_joint = 15, reserved_entry = 32, bypass_entry = 33, second_entry = 34;
    constexpr int shared_middle = 16, shared_tail = 17;
    constexpr int bypass_joint = 19, bypass_middle = 20, bypass_tail = 21;
    mesh.jump(first_source, target, output_local, reserved_entry, 0, true);
    const auto bypass = mesh.jump(first_source, target, output_local, bypass_entry, 1, true);
    const auto second_jump = mesh.jump(second_source, target, output_local, second_entry, 2, true);

    // Only the two available arrivals can route the first signal.
    mesh.arc(target, CB_NODE_DST, reserved_entry, CB_NODE_JOINT, shared_joint);
    mesh.arc(target, CB_NODE_DST, second_entry, CB_NODE_JOINT, shared_joint);
    mesh.arc(target, CB_NODE_JOINT, shared_joint, CB_NODE_JOINT, shared_middle);
    mesh.arc(target, CB_NODE_JOINT, shared_middle, CB_NODE_JOINT, shared_tail);
    mesh.arc(target, CB_NODE_JOINT, compact ? shared_joint : shared_tail,
             CB_NODE_LOCAL, input_local);
    mesh.arc(target, CB_NODE_DST, bypass_entry, CB_NODE_JOINT, bypass_joint);
    mesh.arc(target, CB_NODE_JOINT, bypass_joint, CB_NODE_JOINT, bypass_middle);
    mesh.arc(target, CB_NODE_JOINT, bypass_middle, CB_NODE_JOINT, bypass_tail);
    mesh.arc(target, CB_NODE_JOINT, compact ? bypass_joint : bypass_tail,
             CB_NODE_LOCAL, input_local);
    mesh.arc(target, CB_NODE_JOINT, shared_joint, CB_NODE_LOCAL, secondary_local);
    mesh.arc(target, CB_NODE_DST, background_dst, CB_NODE_LOCAL, input_local);
    mesh.finalize();
    tile.invalidatePlacementCaches();
    require(packedInputJointReservations(tile, &sink, "I0").testBit(shared_joint)
                && !packedInputJointReservations(tile, &sink, "I1").testBit(shared_joint),
            "packing must reserve the shared JOINT for the second driver");

    auto &router = mesh.router;
    std::string reason;
    const bool first_complete = router.moveUnfinishedTrunk(first, nullptr, &reason);
    require(first_complete, reason);
    require(!tile.cb.joint_busy.nodes.testBit(shared_joint),
            compact ? "compact Grounding borrowed another packed input's mandatory JOINT"
                    : "typed Grounding borrowed another packed input's mandatory JOINT");
    expectPath(mesh.route(first), {bypass, mesh.pin(target, input_local, false)});
    const bool second_complete = router.moveUnfinishedTrunk(second, nullptr, &reason);
    require(second_complete, reason);
    expectPath(mesh.route(second), {second_jump, mesh.pin(target, secondary_local, false)});
    require(tile.cb.joint_busy.nodes.testBit(shared_joint),
            "the second input did not use its reserved JOINT");
    mesh.audit();
}

} // namespace

// Check that neither backward Grounding search uses another input's JOINT.
// Called by runRoutingEngineRegression() for 8.5_moving_trunks_respect_grounding_reservations.
void case85()
{
    checkGroundingReservations(false);
    checkGroundingReservations(true);
}

} // namespace routing_engines
