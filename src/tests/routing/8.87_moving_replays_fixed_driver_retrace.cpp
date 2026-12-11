#include "Mesh.h"
#include "../NumericFabricWindow.h"

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <iostream>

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

std::array<int, 16> routeFragment(const Wire &wire)
{
    return {wire.type, wire.from.x, wire.from.y, wire.to.x, wire.to.y,
            wire.local, wire.jump, wire.route_jump, wire.dst, wire.joint, wire.joint2,
            wire.pos, wire.from_node_type, wire.from_node, wire.to_node_type, wire.to_node};
}
// Describe a fragment using its physical coordinates and numeric node IDs.
// Called by case887() when comparing the replay with the route recorded in Example 1.
} // namespace

void case887()
{
    std::ifstream input(std::filesystem::path(__FILE__).replace_extension("json"));
    require(input.good(), "cannot open the fixed-driver routing capture");
    Json::Value capture;
    input >> capture;
    auto &device = Device::current();
    numeric::loadFabricWindow(device, capture, numeric::coord(capture["size"]), {0, 0});
    device.populateReverseRoutingTopology();
    restoreLocalPredecessorOrder(device, capture);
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
    const auto result = pnr::traceBackwardToTakeoff(*sink, pins, hint, index,
        placed_driver, {}, nullptr, nullptr, search["expand"].asUInt64(), fixed_site,
        Engine::moving_trunk, blocked_driver, fixed, preemption, nullptr, reserved,
        nullptr, {}, &work, source, overshoot, search["takeofflimit"].asUInt64());
    require(result.success, "the fixed-driver backward search did not reconnect the captured route");
    require(!result.takeoff_needs_preemption, "the captured route depended on a preempted Takeoff");
    const auto &expected = capture["route"];
    require(expected.size() == 81, "the Example 1 witness must contain 81 fragments");
    require(result.fragments.size() == expected.size(),
            "the fixed-driver search returned " + std::to_string(result.fragments.size()) +
                " fragments instead of 81");
    for (Json::ArrayIndex i = 0; i < expected.size(); ++i)
    {
        const auto fragment = routeFragment(result.fragments[i]);
        require(std::ranges::equal(fragment, expected[i], {}, std::identity{},
                    [](const Json::Value &field) { return field.asInt(); }),
                "the fixed-driver search returned a different physical fragment at " + std::to_string(i));
    }
    std::cout << "fixed-driver Example 1 replay found " << result.fragments.size()
              << " fragments after expanding " << result.expanded << " states\n";
}
// Replay the fixed-driver backward search from the numeric Example 1 snapshot.
// Called by runRoutingEngineRegression() for 8.87_moving_replays_fixed_driver_retrace.
} // namespace routing_engines
