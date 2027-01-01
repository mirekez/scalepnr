#include "Mesh.h"

namespace routing_engines
{
namespace
{

// Dock forward from the fixed driver to the exact reverse-trace anchor.
// Used by case41() to exercise typed LOCAL relays in RouteEndpoints.
// Verify that a five-Tile Takeoff handoff can use a typed relay eight Tiles away.
// Called by case41().
void checkTypedRelay()
{
    using namespace fpga;
    Mesh m;
    const Coord source{0, 4}, relay{8, 4}, anchor{5, 4}, sink{9, 4};
    const auto proposed = m.line({source, relay, anchor, sink});
    m.tile(relay).cb_type->dst_src[anchor_node].nodes.clearBit(proposed[2].jump);
    m.arc(relay, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, 306);
    m.arc(relay, CB_NODE_LOCAL, 306, CB_NODE_LOCAL, 307);
    m.arc(relay, CB_NODE_LOCAL, 307, CB_NODE_SRC, proposed[2].jump);
    m.finalize();
    auto index = pnr::buildBackwardResolveIndex(m.device, sink, 10);
    const NodeMask pins = NodeMask{0, 1} << input_local;
    const auto free_probe = [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
    {
        choice.local = output_local;
        return tile.coord == source && src == proposed[1].jump;
    };
    const auto traced = pnr::visitBackwardTraceToTakeoff(m.tile(sink), pins, source, index, free_probe);
    require(traced.success, "reverse fast transit could not cross the two-LOCAL relay");
    expectPath(traced.fragments, proposed);
    const pnr::FixedDriverTakeoff fixed{&m.tile(source), NodeMask{0, 1} << output_local};
    const auto before = work(Engine::forward_join);
    const auto result = pnr::visitBackwardTraceToTakeoff(
        m.tile(sink), pins, source, index, {}, {}, nullptr, nullptr, 256, {},
        Engine::trace_backward, {}, {&fixed, 1});
    require(result.success && work(Engine::forward_join) > before &&
                result.source_tile == fixed.tile && result.expanded == 2,
            "fixed-driver RouteEndpoints did not finish at the reached anchor");
    expectPath(result.fragments, proposed);
    m.audit();
}

// Reach the second Landing entry after the first exact Takeoff spends one hop's allowance.
// Called by case41() to check forward Takeoff work within the backward trace.
void checkTakeoffLeavesBudgetForAnotherEntry()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{2, 4}, relay{4, 4}, sink{6, 4};
    const auto proposed = mesh.line({source, relay, sink});
    constexpr int disconnected_entry = 2, disconnected_relay = 34;
    mesh.jump(relay, sink, disconnected_relay, disconnected_entry, 1);
    mesh.arc(sink, CB_NODE_DST, disconnected_entry, CB_NODE_LOCAL, input_local);

    constexpr int joint_begin = 40, joint_end = 49;
    for (int joint = joint_begin; joint < joint_end; ++joint)
    {
        mesh.arc(source, CB_NODE_LOCAL, output_local, CB_NODE_JOINT, joint);
        for (int next = joint_begin; next < joint_end; ++next)
            if (next != joint)
                mesh.arc(source, CB_NODE_JOINT, joint, CB_NODE_JOINT, next);
    }

    mesh.finalize();
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(source), NodeMask{0, 1} << output_local};
    constexpr size_t trace_allowance = 4096;
    const auto result = pnr::visitBackwardTraceToTakeoff(
        mesh.tile(sink), NodeMask{0, 1} << input_local, source, index, {}, {},
        nullptr, nullptr, trace_allowance, {}, Engine::trace_backward, {}, {&fixed, 1});
    require(result.success && result.expanded > 1 && result.expansions_used <=
                pnr::route_detail::full_search_states_per_hop + 32,
            "one RouteEndpoints anchor consumed the entire backward trace allowance");
    expectPath(result.fragments, proposed);
    mesh.audit();
}

// Verify that a fixed Takeoff spends states from the same backward trace root.
// Called by case41() with a ceiling below and above the cost of the same two-JUMP path.
void checkTakeoffSharesTraceAllowance(size_t allowance, bool connects)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, relay{2, 4}, sink{4, 4};
    const auto route = mesh.line({source, relay, sink});
    mesh.finalize();
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    const pnr::FixedDriverTakeoff fixed{&mesh.tile(source), NodeMask{0, 1} << output_local};
    const auto before = work(Engine::forward_join);
    const auto result = pnr::visitBackwardTraceToTakeoff(
        mesh.tile(sink), NodeMask{0, 1} << input_local, source, index, {}, {},
        nullptr, nullptr, allowance, {}, Engine::trace_backward, {}, {&fixed, 1});
    const auto join_work = work(Engine::forward_join) - before;
    require(result.expanded == 1 && join_work > 0 && result.expanded + join_work <= allowance,
            "the fixed Takeoff started with extra states outside its backward root");
    require(result.success == connects, "the bounded Takeoff returned the wrong result");
    if (connects)
        expectPath(result.fragments, route);
    else
        require(result.fragments.empty(), "an exhausted Takeoff retained a partial route");
    mesh.audit();
}

} // namespace

// Verify fixed-driver Takeoff at a reached anchor and across alternative ingress entries.
// Used by runRoutingEngineRegression() for 4.1_fixed_driver_takeoff.
// Verify typed fixed-driver Takeoff and the work cap at each exact anchor.
// Called by runRoutingEngineRegression() for 4.1_fixed_driver_takeoff.
void case41()
{
    checkTypedRelay();
    checkTakeoffLeavesBudgetForAnotherEntry();
    checkTakeoffSharesTraceAllowance(2, false);
    checkTakeoffSharesTraceAllowance(12, true);
}

} // namespace routing_engines
