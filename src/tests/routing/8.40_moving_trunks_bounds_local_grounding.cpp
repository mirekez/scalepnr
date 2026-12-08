#include "FastSearch.h"
#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{
namespace
{

void checkLocalGroundingOvershoot(int detour, int allowance, bool expected)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{8, 2}, source_hint{7, 2}, entry{8, 4}, sink{8, 8};
    constexpr int relay = 150;
    connection(mesh, driver, sink);
    const auto takeoff = mesh.jump(driver, entry, output_local, landing_node, 0, true);
    mesh.arc(entry, CB_NODE_DST, landing_node, CB_NODE_LOCAL, relay);

    const int outer = sink.x - detour;
    const auto link = [&](Coord from, Coord to)
    {
        auto &departure = mesh.tile(from);
        auto &landing = mesh.tile(to);
        CBType::ResolvedLocal hop{};
        hop.delta = to - from;
        hop.target_cb_type_id = landing.cb_type->type_id;
        hop.target_nodes.setBit(to == sink ? input_local : relay);
        departure.cb_type->local_by_local[relay].push_back(hop);
    };
    // Add one resolved numeric LOCAL link along the fixture's terminal chain.
    // Called for the three sides of that chain in checkLocalGroundingOvershoot().
    for (int x = entry.x; x > outer; --x)
        link({x, entry.y}, {x - 1, entry.y});
    for (int y = entry.y; y < sink.y; ++y)
        link({outer, y}, {outer, y + 1});
    for (int x = outer; x < sink.x; ++x)
        link({x, sink.y}, {x + 1, sink.y});
    mesh.finalize();

    auto index = mesh.router.backwardResolveIndex(sink, 10);
    NodeMask inputs;
    inputs.setBit(input_local);
    const auto probe = [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
    {
        choice.local = output_local;
        return tile.coord == driver && src == takeoff.jump;
    };
    // Accept the only Takeoff after Grounding offers its exact incoming DST.
    // Passed to traceBackwardToTakeoff() in checkLocalGroundingOvershoot().
    bool wider_landing_seen = false;
    const auto result = pnr::traceBackwardToTakeoff(
        mesh.tile(sink), inputs, source_hint, index, probe, {}, nullptr, nullptr, 2000, {},
        Engine::moving_trunk, {}, {}, {}, nullptr, {}, nullptr, {}, nullptr, driver,
        {.tiles = allowance, .wider_landing_seen = &wider_landing_seen});
    require(result.success == expected,
            std::format("typed Grounding with detour {} and allowance {} returned {}",
                        detour, allowance, result.success));
    require(wider_landing_seen == (detour == pnr::held_route_overshoot_tiles && !expected),
            "the trace reported the wrong wider Grounding alternative");
    if (expected)
    {
        expectPath(result.fragments, {takeoff, mesh.pin(sink, input_local, false)});
        const auto local_hops = std::ranges::count_if(result.fragments, [](const Wire &wire)
        {
            return wire.type == Wire::WIRE_ROUTE_EDGE && wire.from != wire.to &&
                wire.from_node_type == CB_NODE_LOCAL && wire.to_node_type == CB_NODE_LOCAL;
        });
        // Count the resolved LOCAL chain separately from the fixture's physical JUMP.
        // Called by checkLocalGroundingOvershoot() to verify the accepted route.
        require(local_hops == 2 * detour + sink.y - entry.y,
                "the trace lost a resolved LOCAL link");
    }

    mesh.audit();
}
// Trace a single legal Takeoff and a typed Grounding chain with a controlled lateral detour.
// Called by case840() at the ordinary and widened corridor boundaries.

} // namespace

void case840()
{
    checkLocalGroundingOvershoot(5, pnr::route_overshoot_tiles, true);
    checkLocalGroundingOvershoot(7, pnr::route_overshoot_tiles, false);
    checkLocalGroundingOvershoot(7, pnr::held_route_overshoot_tiles, true);
    checkLocalGroundingOvershoot(8, pnr::held_route_overshoot_tiles, false);
}
// Check that typed LOCAL Grounding uses the same active overshoot allowance as JUMPs.
// Called by runRoutingEngineRegression() for 8.40_moving_trunks_bounds_local_grounding.

} // namespace routing_engines
