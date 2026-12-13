#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{

static void checkSharedMovingScanAllowance(bool typed_grounding)
{
    using namespace fpga;
    using namespace pnr;

    Mesh mesh(20, 10);
    constexpr Coord source{2, 4}, sink{14, 4};
    const auto task = connection(mesh, source, sink);
    Route expected{mesh.pin(source, output_local, true)};
    for (int x = source.x; x < sink.x; ++x)
        expected.push_back(mesh.jump({x, source.y}, {x + 1, source.y},
            x == source.x ? output_local : landing_node, landing_node, 0, x == source.x));
    if (typed_grounding)
    {
        constexpr int relay_local = 190;
        mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_LOCAL, relay_local);
        mesh.arc(sink, CB_NODE_LOCAL, relay_local, CB_NODE_LOCAL, input_local);
        expected.push_back(mesh.pin(sink, input_local, false));
    }
    else
        mesh.ground(expected, sink, landing_node);
    mesh.finalize();

    auto index = buildBackwardResolveIndex(mesh.device, sink, 20);
    const NodeMask pins = NodeMask{0, 1} << input_local;
    const auto probe = [&](Tile &tile, int src, BackwardTakeoffChoice &choice)
    {
        choice.local = output_local;
        return tile.coord == source && src == expected[1].jump;
    };
    // Accept the exact Takeoff from the placed driver at the end of the route.
    // Passed to traceBackwardToTakeoff() for both scan allowances.
    const auto place = [&](Tile &tile) { return tile.coord == source; };
    // Expose one legal driver Tile through the Moving placement interface.
    // Passed to traceBackwardToTakeoff() for both scan allowances.
    const auto trace = [&](size_t &scan_work)
    {
        return runIsolatedMovingTrace(mesh.router, task.net_name, [&]
        {
            const BackwardTakeoffCancel stop = [&] { return mesh.router.routeStageSearchCancelled(); };
            return traceBackwardToTakeoff(mesh.tile(sink), pins, source, index,
                probe, stop, nullptr, nullptr, route_detail::full_search_states_per_hop, place,
                Engine::moving_trunk, {}, {}, {}, nullptr, {}, nullptr, {}, &scan_work);
        });
    };
    // Keep the per-root allowance unchanged while varying the remaining scan work.
    // Called by checkSharedMovingScanAllowance() with and without sufficient scan work.

    constexpr size_t small_allowance = 6;
    size_t scan_work = small_allowance;
    const auto limited = trace(scan_work);
    require(!limited.success && limited.expansion_limit_reached &&
                limited.expansions_used == small_allowance && scan_work == 0 &&
                limited.fragments.empty(),
            "Backward used " + std::to_string(limited.expansions_used) +
                " states with only six available for its Moving scan");

    constexpr size_t sufficient_allowance = 30;
    scan_work = sufficient_allowance;
    auto routed = trace(scan_work);
    require(routed.success && routed.expansions_used + scan_work == sufficient_allowance,
            "Backward lost its Takeoff with sufficient scan work");
    require(routed.fragments.back().type == Wire::WIRE_TILE_PIN &&
                routed.fragments.back().local == input_local,
            "Backward did not Ground the exact input LOCAL");
    routed.fragments.insert(routed.fragments.begin(), expected.front());
    mesh.store(task, std::move(routed.fragments));
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Verify the scan cap at both a compact ingress and a typed Grounding entry.
// Called by case835() for the two Grounding fixtures.

void case835()
{
    checkSharedMovingScanAllowance(false);
    checkSharedMovingScanAllowance(true);
}
// Exercise shared Moving scan work across Grounding and physical backward expansions.
// Called by runRoutingEngineRegression() for 8.35_moving_trunks_share_scan_work_with_grounding.

} // namespace routing_engines
