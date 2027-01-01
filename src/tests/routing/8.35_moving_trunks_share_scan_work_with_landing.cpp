#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{

// Verify the scan cap at both a compact ingress and a typed Landing entry.
// Called by case835() for the two Landing fixtures.
static void checkSharedMovingScanAllowance(bool typed_landing)
{
    using namespace fpga;
    using namespace pnr;

    Mesh mesh(20, 10);
    constexpr Coord source{2, 4}, sink{14, 4};
    const auto task = connection(mesh, source, sink);
    Route expected{mesh.pin(source, output_local, true)};
    for (int x = source.x; x < sink.x; ++x)
        expected.push_back(mesh.jump({x, source.y}, {x + 1, source.y},
            x == source.x ? output_local : anchor_node, anchor_node, 0, x == source.x));
    if (typed_landing)
    {
        constexpr int relay_local = 190;
        mesh.arc(sink, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, relay_local);
        mesh.arc(sink, CB_NODE_LOCAL, relay_local, CB_NODE_LOCAL, input_local);
        expected.push_back(mesh.pin(sink, input_local, false));
    }
    else
        mesh.ground(expected, sink, anchor_node);
    mesh.finalize();

    auto index = buildBackwardResolveIndex(mesh.device, sink, 20);
    const NodeMask pins = NodeMask{0, 1} << input_local;
    // Accept the exact Takeoff from the placed driver at the end of the route.
    // Passed to visitBackwardTraceToTakeoff() for both scan allowances.
    const auto probe = [&](Tile &tile, int src, BackwardTakeoffChoice &choice)
    {
        choice.local = output_local;
        return tile.coord == source && src == expected[1].jump;
    };
    // Expose one legal driver Tile through the Moving placement interface.
    // Passed to visitBackwardTraceToTakeoff() for both scan allowances.
    const auto place = [&](Tile &tile) { return tile.coord == source; };
    // Keep the per-root allowance unchanged while varying the remaining scan work.
    // Called by checkSharedMovingScanAllowance() with and without sufficient scan work.
    const auto trace = [&](size_t &scan_work)
    {
        return runIsolatedMovingTrace(mesh.router, task.net_name, [&]
        {
            const BackwardTakeoffCancel stop = [&] { return mesh.router.routeStageSearchCancelled(); };
            return visitBackwardTraceToTakeoff(mesh.tile(sink), pins, source, index,
                probe, stop, nullptr, nullptr, route_detail::full_search_states_per_hop, place,
                Engine::moving_trunk, {}, {}, {}, nullptr, {}, nullptr, {}, &scan_work);
        });
    };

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

// Exercise shared Moving scan work across Landing and physical backward expansions.
// Called by runRoutingEngineRegression() for 8.35_moving_trunks_share_scan_work_with_landing.
void case835()
{
    checkSharedMovingScanAllowance(false);
    checkSharedMovingScanAllowance(true);
}

} // namespace routing_engines
