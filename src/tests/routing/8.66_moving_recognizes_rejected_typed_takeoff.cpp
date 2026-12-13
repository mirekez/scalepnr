#include "Mesh.h"
#include "MovingLimits.h"
#include "RouteHelpers.h"

#include <algorithm>

namespace routing_engines
{

void case866()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{3, 3}, relay{5, 4}, sink{6, 4};
    constexpr int takeoff_joint = 61, takeoff_relay = 62;
    mesh.arc(driver, CB_NODE_LOCAL, output_local, CB_NODE_JOINT, takeoff_joint);
    mesh.arc(driver, CB_NODE_JOINT, takeoff_joint, CB_NODE_LOCAL, takeoff_relay);
    Route expected{mesh.jump(driver, relay, takeoff_relay, landing_node, 0, true),
                   mesh.jump(relay, sink, landing_node)};
    mesh.ground(expected, sink, landing_node);
    mesh.finalize();

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 12);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(driver), NodeMask{0, 1} << output_local};
    const auto search = [&](const pnr::TakeoffPathAccept &accept)
    {
        return runIsolatedMovingTrace(mesh.router, "typed Takeoff replay", [&]
        {
            const pnr::BackwardTakeoffCancel stop = [&] { return mesh.router.routeStageSearchCancelled(); };
            return pnr::traceBackwardToTakeoff(
                mesh.tile(sink), NodeMask{0, 1} << input_local, driver, index, {}, stop,
                nullptr, nullptr, 256, {}, Engine::moving_trunk, {}, {&fixed, 1}, {},
                nullptr, {}, nullptr, accept, nullptr, driver);
        });
    };
    // Trace from the held input to the mapped output and apply the caller's route filter.
    // Called before and after recording a refused path in case866().

    auto refused = search({});
    require(refused.success && refused.used_fixed_takeoff && !refused.fragments.empty(),
            "the fixed driver did not reach the reverse trace through typed Takeoff arcs");
    expectPath(refused.fragments, expected);
    auto &first = refused.fragments.front();
    require(first.type == Wire::WIRE_ROUTE_EDGE && first.from_node == output_local &&
            first.to_node == takeoff_joint, "the first fragment does not identify the typed Takeoff");
    first.local = first.local == output_local ? -1 : output_local;
    auto jump = std::ranges::find_if(refused.fragments, [](const Wire &wire)
    {
        return wire.type == Wire::WIRE_ROUTE_EDGE && wire.from_node_type == CB_NODE_SRC &&
               wire.to_node_type == CB_NODE_DST;
    });
    // Locate the typed physical JUMP after the intermediate driver Crossbar arcs.
    // Called by case866() for each fragment of the returned path.
    require(jump != refused.fragments.end(), "the typed Takeoff lacked its physical JUMP");
    jump->local = jump->local == output_local ? -1 : output_local;
    jump->jump = jump->jump == jump->from_node ? -1 : jump->from_node;
    jump->dst = jump->dst == jump->to_node ? -1 : jump->to_node;

    size_t same_path_refusals = 0;
    const auto retry = search([&](std::span<const Wire> path)
    {
        if (!std::ranges::equal(path, refused.fragments, pnr::samePhysicalFragment))
            return true;
        ++same_path_refusals;
        return false;
    });
    // Reject the same complete path after preemption refused to replace its incumbent.
    // Called by the backward trace when it joins a candidate Takeoff to its suffix.
    require(!retry.success && same_path_refusals > 0,
            "the retry accepted the same typed path with different compact fragment fields");

    Wire different = first;
    different.to_node = takeoff_joint + 1;
    require(!pnr::samePhysicalFragment(first, different), "a different typed JOINT was treated as identical");
    different = *jump;
    ++different.route_jump;
    require(!pnr::samePhysicalFragment(*jump, different), "distinct resolved JUMPs were treated as identical");
    mesh.audit();
}
// Replay Moving Trunks' rejected-path filter around a real typed Takeoff and backward join.
// Called by runRoutingEngineRegression() for 8.66_moving_recognizes_rejected_typed_takeoff.

} // namespace routing_engines
