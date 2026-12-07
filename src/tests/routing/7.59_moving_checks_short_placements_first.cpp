#include "Mesh.h"
#include "TraceRouteForward.h"

namespace routing_engines
{

void case759()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{1, 8}, first{1, 7}, old{1, 0}, selected{5, 7};
    constexpr int lanes = 14, first_lane_dst = 80;
    auto &sink = mesh.cell(old, "moving_sink", {{"I0", false}}, true);
    mesh.packable(selected);
    Route expected{mesh.jump(driver, first, output_local, landing_node, 0, true),
                   mesh.jump(first, selected, landing_node)};
    mesh.ground(expected, selected, landing_node);
    for (int y = first.y; y > old.y; --y)
        mesh.jump({first.x, y}, {first.x, y - 1}, landing_node);
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(old, {old.x + 1, old.y}, landing_node, first_lane_dst + lane, lane);
        for (int x = old.x + 1; x < old.x + 4; ++x)
            for (int arrival = 0; arrival < lanes; ++arrival)
                mesh.jump({x, old.y}, {x + 1, old.y}, first_lane_dst + arrival,
                          first_lane_dst + lane, lane);
    }
    mesh.finalize();

    pnr::RouteEndpoints endpoint{[&](Tile &tile, int dst, bool owns_dst, Route &terminal)
    {
        if (tile.coord != selected)
            return false;
        const auto pins = tile.getPinNodes(sink.cell_ref->type, "I0", sink.pos);
        if (!pnr::targetDstCanEnterPin(tile, dst, pins, owns_dst))
            return false;
        terminal.assign(expected.end() - 2, expected.end());
        return true;
    }};
    endpoint.placement_allowed = [&](Tile &tile) { return tile.coord == selected; };
    const auto traced = pnr::routeForwardToPlacement({{&mesh.tile(driver), output_local, CB_NODE_LOCAL}},
        endpoint, 0, nullptr, {}, old, nullptr, nullptr, {}, Engine::moving_destination,
        100, false, 2000);
    require(traced.success && traced.expanded < 32,
            "the long path spent the first landing's allowance before the nearby placement was tried");
    expectPath(traced.fragments, expected);
    mesh.audit();
}
// Check the short placement paths before the old heading can exhaust a landing's allowance.
// Called by runRoutingEngineRegression() for 7.59_moving_checks_short_placements_first.
// Each lane needs its own physical JUMP and arrival in the decoy corridor.

} // namespace routing_engines
