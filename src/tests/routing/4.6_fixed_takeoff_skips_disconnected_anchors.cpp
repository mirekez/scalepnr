#include "Mesh.h"

namespace routing_engines
{

// Check a fixed driver's reachable component when a dead-end branch is thousands of nodes long.
// Called by case46() as a stack-depth control.
// Each LOCAL-to-LOCAL arc advances the component toward the next Tile.
static void checkDeepReachability()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{2, 4}, relay{5, 4}, sink{8, 4};
    const auto accepted = mesh.line({source, relay, sink});
    constexpr std::array dead_end{
        Coord{1, 4}, Coord{0, 4}, Coord{0, 5},
        Coord{1, 5}, Coord{2, 5}, Coord{2, 6},
        Coord{1, 6}, Coord{0, 6}, Coord{0, 7}};
    constexpr int first_local = 1000, last_local = 1975, decoy_dst = 90;
    mesh.jump(source, dead_end.front(), output_local, decoy_dst, 1, true);
    for (size_t i = 0; i < dead_end.size(); ++i)
    {
        const Coord at = dead_end[i];
        mesh.arc(at, CB_NODE_DST, decoy_dst, CB_NODE_LOCAL, first_local);
        for (int local = first_local; local < last_local; ++local)
            mesh.arc(at, CB_NODE_LOCAL, local, CB_NODE_LOCAL, local + 1);
        if (i + 1 < dead_end.size())
            mesh.jump(at, dead_end[i + 1], last_local, decoy_dst, 1, true);
    }

    mesh.finalize();
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(source), NodeMask{0, 1} << output_local};
    const auto before = work(Engine::forward_join);
    const auto result = pnr::traceBackwardToTakeoff(
        mesh.tile(sink), NodeMask{0, 1} << input_local, source, index, {}, {},
        nullptr, nullptr, 128, {}, Engine::trace_backward, {}, {&fixed, 1});
    require(result.success && work(Engine::forward_join) - before >= 8000,
            "the fixed Takeoff did not survive the deep reachable component");
    expectPath(result.fragments, accepted);
    mesh.audit();
}

// Check that fixed Takeoff tries the SRC pointing directly to the traced DST before a detour.
// Called by case46() to isolate forward RouteEndpoints from the backward anchor selection.
// The decoy requires sequential LOCAL arcs to consume the small state allowance in numeric order.
static void checkDirectionPriority()
{
    using namespace fpga;
    Mesh mesh;
    const Coord driver{2, 4}, detour{2, 5}, anchor{4, 4};
    constexpr int detour_dst = 90;
    constexpr size_t state_limit = 12;
    const auto direct = mesh.jump(driver, anchor, output_local, landing_node, 1, true);
    const auto decoy = mesh.jump(driver, detour, output_local, detour_dst, 1, true);
    require(decoy.jump < direct.jump, "the detour must precede the direct SRC in numeric order");
    mesh.arc(detour, CB_NODE_DST, detour_dst, CB_NODE_LOCAL, 100);
    for (int local = 100; local < 100 + static_cast<int>(state_limit); ++local)
        mesh.arc(detour, CB_NODE_LOCAL, local, CB_NODE_LOCAL, local + 1);

    Route expected{direct};
    mesh.ground(expected, anchor, landing_node);
    mesh.finalize();

    Route prefix;
    size_t remaining = state_limit;
    require(pnr::fastSearchToTakeoffAnchor(mesh.tile(driver), NodeMask{0, 1} << output_local,
                                      mesh.tile(anchor), landing_node, prefix, remaining),
            "the perpendicular detour exhausted RouteEndpoints before the direct SRC was tried");
    require(state_limit - remaining == 2, "fixed Takeoff expanded nodes outside the direct path");
    prefix.insert(prefix.end(), std::next(expected.begin()), expected.end());
    expectPath(prefix, expected);
    mesh.audit();
}

void case46()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{2, 4}, relay{5, 4}, sink{8, 4};
    const auto accepted = mesh.line({source, relay, sink});
    constexpr int dead_ingresses = 4;
    for (int i = 0; i < dead_ingresses; ++i)
    {
        const int ingress = 2 + i;
        const int landing = 34 + i;
        mesh.jump(relay, sink, landing, ingress, i + 1);
        mesh.arc(sink, CB_NODE_DST, ingress, CB_NODE_LOCAL, input_local);
    }

    constexpr int first_joint = 40, last_joint = 48;
    for (int joint = first_joint; joint <= last_joint; ++joint)
    {
        mesh.arc(source, CB_NODE_LOCAL, output_local, CB_NODE_JOINT, joint);
        for (int next = first_joint; next <= last_joint; ++next)
            if (next != joint)
                mesh.arc(source, CB_NODE_JOINT, joint, CB_NODE_JOINT, next);
    }

    mesh.finalize();
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(source), NodeMask{0, 1} << output_local};
    const auto before = work(Engine::forward_join);
    const auto result = pnr::traceBackwardToTakeoff(
        mesh.tile(sink), NodeMask{0, 1} << input_local, source, index, {}, {},
        nullptr, nullptr, 128, {}, Engine::trace_backward, {}, {&fixed, 1});
    require(result.success && result.used_fixed_takeoff && result.source_tile == fixed.tile,
            "disconnected reverse anchors exhausted fixed-driver RouteEndpoints");
    require(work(Engine::forward_join) - before < 32 && result.expanded > 2,
            "RouteEndpoints ran on an unreachable reverse anchor");
    expectPath(result.fragments, accepted);
    mesh.audit();
    checkDeepReachability();
    checkDirectionPriority();
}
// Verify that disconnected reverse anchors leave enough work to reach the real Takeoff.
// Called by runRoutingEngineRegression() for 4.6_fixed_takeoff_skips_disconnected_anchors.
// Each synthetic jump and JOINT arc belongs to a distinct Crossbar row and resolves independently.

} // namespace routing_engines
