#include "Mesh.h"
#include "MovingLimits.h"
#include "RouteHelpers.h"

#include <algorithm>

namespace routing_engines
{

// Replay Moving Trunks' rejected-path filter around a real typed Takeoff and backward join.
// Called by runRoutingEngineRegression() for 8.66_moving_recognizes_rejected_typed_takeoff.
void case866()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{3, 3}, relay{5, 4}, sink{6, 4};
    constexpr int takeoff_joint = 61, takeoff_relay = 62;
    mesh.arc(driver, CB_NODE_LOCAL, output_local, CB_NODE_JOINT, takeoff_joint);
    mesh.arc(driver, CB_NODE_JOINT, takeoff_joint, CB_NODE_LOCAL, takeoff_relay);
    Route expected{mesh.jump(driver, relay, takeoff_relay, anchor_node, 0, true),
                   mesh.jump(relay, sink, anchor_node)};
    mesh.ground(expected, sink, anchor_node);
    mesh.finalize();

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 12);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(driver), NodeMask{0, 1} << output_local};
    // Trace from the held input to the mapped output and apply the caller's route filter.
    // Called before and after recording a refused path in case866().
    const auto search = [&](const pnr::TakeoffPathAccept &accept)
    {
        return runIsolatedMovingTrace(mesh.router, "typed Takeoff replay", [&]
        {
            const pnr::BackwardTakeoffCancel stop = [&] { return mesh.router.routeStageSearchCancelled(); };
            return pnr::visitBackwardTraceToTakeoff(
                mesh.tile(sink), NodeMask{0, 1} << input_local, driver, index, {}, stop,
                nullptr, nullptr, 256, {}, Engine::moving_trunk, {}, {&fixed, 1}, {},
                nullptr, {}, nullptr, accept, nullptr, driver);
        });
    };

    auto refused = search({});
    require(refused.success && refused.used_fixed_takeoff && !refused.fragments.empty(),
            "the fixed driver did not reach the reverse trace through typed Takeoff arcs");
    expectPath(refused.fragments, expected);
    auto &first = refused.fragments.front();
    require(first.type == Wire::WIRE_ROUTE_EDGE && first.from_node == output_local &&
            first.to_node == takeoff_joint, "the first fragment does not identify the typed Takeoff");
    first.local = first.local == output_local ? -1 : output_local;
    // Locate the typed physical JUMP after the intermediate driver Crossbar arcs.
    // Called by case866() for each fragment of the returned path.
    auto jump = std::ranges::find_if(refused.fragments, [](const Wire &wire)
    {
        return wire.type == Wire::WIRE_ROUTE_EDGE && wire.from_node_type == CB_NODE_SRC &&
               wire.to_node_type == CB_NODE_DST;
    });
    require(jump != refused.fragments.end(), "the typed Takeoff lacked its physical JUMP");
    jump->local = jump->local == output_local ? -1 : output_local;
    jump->jump = jump->jump == jump->from_node ? -1 : jump->from_node;
    jump->dst = jump->dst == jump->to_node ? -1 : jump->to_node;

    size_t same_path_refusals = 0;
    // Reject the same complete path after preemption refused to replace its incumbent.
    // Called by the backward trace when it joins a candidate Takeoff to its suffix.
    const auto retry = search([&](std::span<const Wire> path)
    {
        if (!pnr::samePhysicalPath(path, refused.fragments))
            return true;
        ++same_path_refusals;
        return false;
    });
    require(!retry.success && same_path_refusals > 0,
            "the retry accepted the same typed path with different compact fragment fields");

    Wire different = first;
    different.to_node = takeoff_joint + 1;
    require(!pnr::samePhysicalFragment(first, different), "a different typed JOINT was treated as identical");
    different = *jump;
    ++different.route_jump;
    require(!pnr::samePhysicalFragment(*jump, different), "distinct resolved JUMPs were treated as identical");
    // The same intermediate JUMP can be stored as a DST-to-SRC arc and a resolved JUMP.
    const Wire &hop = expected.at(1);
    Wire arc;
    arc.type = Wire::WIRE_ROUTE_EDGE;
    arc.from = arc.to = relay;
    arc.from_node_type = CB_NODE_DST;
    arc.from_node = hop.local;
    arc.to_node_type = CB_NODE_SRC;
    arc.to_node = hop.jump;
    Wire resolved;
    resolved.type = Wire::WIRE_ROUTE_EDGE;
    resolved.from = relay;
    resolved.to = sink;
    resolved.from_node_type = CB_NODE_SRC;
    resolved.from_node = hop.jump;
    resolved.to_node_type = CB_NODE_DST;
    resolved.to_node = hop.dst;
    resolved.route_jump = hop.route_jump;
    auto expanded = expected;
    expanded[1] = arc;
    expanded.insert(expanded.begin() + 2, resolved);
    require(pnr::samePhysicalPath(expected, expanded) && pnr::samePhysicalPath(expanded, expected),
            "the same transit was retried using a different fragment encoding");
    ++expanded[2].route_jump;
    require(!pnr::samePhysicalPath(expected, expanded), "the retry filter merged distinct resolved JUMPs");
    --expanded[2].route_jump;
    ++expanded[1].from_node;
    require(!pnr::samePhysicalPath(expected, expanded), "the retry filter ignored a different transit DST");
    mesh.audit();
}

} // namespace routing_engines
