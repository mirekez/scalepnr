#include "Mesh.h"
#include "MovingLimits.h"
#include "../NumericFabricWindow.h"

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <unordered_set>

namespace routing_engines
{
namespace
{
using namespace fpga;
namespace numeric = fpga::numeric_window_replay;

void restoreLocalPredecessorOrder(Device &device, const Json::Value &capture)
{
    for (const auto &row : capture["incoming_locals"])
    {
        const auto at = numeric::coord(row);
        const BackwardLocalKey key{at.x, at.y, CBNodeNameType(numeric::number(row, 2)),
                                   numeric::number(row, 3)};
        auto &sources = device.incoming_local_sources.at(key);
        const auto &ordered = row[4];
        require(sources.size() == ordered.size(), "captured LOCAL predecessor count changed");
        for (Json::ArrayIndex i = 0; i < ordered.size(); ++i)
        {
            const auto from = numeric::coord(ordered[i]);
            const int local = numeric::number(ordered[i], 2);
            const auto match = std::ranges::find_if(sources.begin() + i, sources.end(),
                [&](const BackwardLocalSource &source)
                { return source.tile->coord == from && source.local == local; });
            require(match != sources.end(), "captured LOCAL predecessor is absent from the replay");
            std::iter_swap(sources.begin() + i, match);
        }
    }
}
// Restore the captured visitation order while checking each LOCAL predecessor against the rebuilt fabric.
// Called by case887() after Device::populateReverseRoutingTopology().
// Each destination owns an ordered list of predecessors that a bitmask cannot represent.

void checkTileNeighbors(Device &device)
{
    for (const Tile &source : device.tile_grid)
    {
        std::unordered_set<const Tile *> visited;
        std::vector<const Tile *> expected;
        const auto remember = [&](const Tile *target)
        {
            if (visited.insert(target).second)
                expected.push_back(target);
            return false;
        };
        // Keep the first occurrence of each exact Tile in physical link order.
        // Called while streaming JUMP and dedicated LOCAL destinations.
        if (source.cb_type)
        {
            for (const auto &[src, links] : source.cb_type->dst_by_src.values)
            {
                Device::JumpTargetCursor cursor;
                TileJumpTarget jump;
                while (device.nextJumpTarget(source, src, cursor, jump))
                    remember(jump.tile);
            }
            for (const auto &[local, links] : source.cb_type->local_by_local.values)
                device.visitLocalTargets(source, local, [&](const TileLocalTarget &target)
                { return remember(target.tile); });
        }

        const auto indexed = device.routingTileNeighbors(source);
        require(indexed.has_value(), "loaded Tile is missing its routing neighbors");
        const auto ordered = std::span(expected);
        const size_t jump_count = indexed->jumps.size();
        require(jump_count + indexed->locals.size() == ordered.size() &&
                    std::ranges::equal(indexed->jumps, ordered.first(jump_count)) &&
                    std::ranges::equal(indexed->locals, ordered.subspan(jump_count)),
                "indexed Tile neighbors differ from ordered physical links");
    }
}
// Compare the loaded Tile graph with the original physical JUMP and LOCAL enumeration.
// Called by case887() after populating reverse topology.
// Each mapped link must be resolved to verify its exact Tile and traversal order.

} // namespace

void case887()
{
    std::ifstream input(std::filesystem::path(__FILE__).replace_extension("json"));
    require(input.good(), "cannot open the fixed-driver routing capture");
    Json::Value capture;
    input >> capture;
    auto &tech = technology::Tech::current();
    tech.init();
    auto &router = tech.route;
    auto &device = Device::current();
    numeric::loadFabricWindow(device, capture, numeric::coord(capture["size"]), {0, 0});
    device.populateReverseRoutingTopology();
    restoreLocalPredecessorOrder(device, capture);
    checkTileNeighbors(device);
    const auto &layout = capture["jump_layout"];
    device.jumps_stay_on_routing_tiles = numeric::number(layout, 0) != 0;
    device.maximum_jump_span = numeric::coord(layout, 1);

    const auto &search = capture["search"];
    const auto at = numeric::coord(search["target"]);
    const auto hint = numeric::coord(search["hint"]);
    pnr::BackwardResolveIndex index;
    index.device = &device;
    index.center = numeric::coord(search["index"]);
    index.radius = numeric::number(search["index"], 2);
    require(search["takeoffs"].size() == 1, "the capture must have one fixed driver Crossbar");
    const auto &start = search["takeoffs"][0];
    const auto source = numeric::coord(start);
    const std::array fixed{pnr::FixedDriverTakeoff{
        device.getTile(source.x, source.y), numeric::mask(start[2])}};
    auto *sink = device.getTile(at.x, at.y);
    require(fixed.front().tile && sink, "captured routing endpoints are outside the replay window");
    const auto pins = numeric::mask(search["sink"]);
    const auto reserved = numeric::mask(search["reserved"]);
    size_t work = search["work"].asUInt64();
    const pnr::RouteOvershoot overshoot{.tiles = search["overshoot"].asInt()};
    const pnr::BackwardTakeoffProbe placed_driver = [](Tile &, int, pnr::BackwardTakeoffChoice &)
    { return false; };
    const pnr::BackwardBlockedTakeoffProbe blocked_driver = [](Tile &, int, Tile &, int,
                                                              pnr::BackwardTakeoffChoice &)
    { return false; };
    const pnr::FixedTakeoffPreemptionProbe preemption = [](const Wire &, bool)
    { return false; };
    const auto fixed_site = [&](Tile &tile) { return &tile == fixed.front().tile; };
    // Keep the fixed-driver search's callback configuration while rejecting occupied Takeoffs.
    // Passed to traceBackwardToTakeoff() to verify the recorded free route.
    startMovingStageTimers(router);
    auto result = runIsolatedMovingTrace(router, "Example 1 fixed-driver replay", [&]
    {
        const pnr::BackwardTakeoffCancel stop = [&] { return router.routeStageSearchCancelled(); };
        return pnr::traceBackwardToTakeoff(*sink, pins, hint, index,
            placed_driver, stop, nullptr, nullptr, search["expand"].asUInt64(), fixed_site,
            Engine::moving_trunk, blocked_driver, fixed, preemption, nullptr, reserved,
            nullptr, {}, &work, source, overshoot, search["takeofflimit"].asUInt64());
    });
    require(result.success, "the fixed-driver backward search did not reconnect the captured route");
    require(!result.takeoff_needs_preemption, "the captured route depended on a preempted Takeoff");
    require(capture["route"].size() == 81, "the original Example 1 witness must contain 81 fragments");
    const auto fragments = result.fragments.size();
    require(fragments <= 45,
            "the fixed-driver search returned " + std::to_string(result.fragments.size()) +
                " fragments despite a free 45-fragment route");
    require(!result.fragments.empty() && result.fragments.front().from == source &&
                result.fragments.back().to == at && pins.testBit(result.fragments.back().local) &&
                fixed.front().output_locals.testBit(result.takeoff.local),
            "the replay must use the captured driver and sink pins");
    Wire source_pin;
    source_pin.type = Wire::WIRE_TILE_PIN;
    source_pin.from = source_pin.to = source;
    source_pin.local = result.takeoff.local;
    source_pin.setPinDirection(TILE_PIN_OUTPUT);
    result.fragments.insert(result.fragments.begin(), source_pin);
    require(isRouteComplete(result.fragments) && pnr::commitPreparedRoute(result.fragments),
            "the shorter route could not acquire its physical leases");
    std::cout << "fixed-driver Example 1 replay found " << fragments
              << " fragments within " << search["work"].asUInt64() - work << " search states\n";
}
// Replay the fixed-driver backward search from the numeric Example 1 snapshot.
// Called by runRoutingEngineRegression() for 8.87_moving_replays_fixed_driver_retrace.
} // namespace routing_engines
