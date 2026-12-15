#include "Mesh.h"
#include "TraceRouteForward.h"

#include <algorithm>
#include <array>

namespace routing_engines
{

static void checkDirectGrounding(bool mapped)
{
    using namespace fpga;
    using pnr::RouteEndpoints;
    Mesh mesh(18, 12);
    constexpr Coord driver{3, 3}, first{6, 3}, decoy{8, 3}, relay{7, 4}, sink{12, 3};
    const auto task = connection(mesh, driver, sink);
    const auto expected = mesh.line({driver, first, relay, sink});
    constexpr int decoy_arrival = 76, unrelated_arrival = 77, bad_terminal = 78;
    mesh.jump(first, decoy, landing_node, decoy_arrival, 1);
    mesh.jump(decoy, {11, 2}, decoy_arrival, unrelated_arrival);
    Route longer{mesh.jump({11, 2}, sink, unrelated_arrival, bad_terminal)};
    mesh.ground(longer, sink, bad_terminal);
    mesh.finalize();

    auto &target = mesh.tile(sink);
    const std::array targets{&target};
    bool tried_unmapped = false, reversed_outside_window = false, tried_reverse = false;
    RouteEndpoints endpoints{[&](Tile &tile, int dst, bool, std::vector<Wire> &terminal)
    {
        if (&tile != &target)
        {
            tried_unmapped = true;
            return false;
        }
        const auto &entries = pnr::localSearchEntries(*tile.cb_type, input_local);
        const auto entry = std::ranges::find(entries, dst, &CBType::TerminalEntry::dst);
        if (entry == entries.end())
            return false;
        terminal = RouteEndpoints::compactIngress(tile, input_local, *entry).suffix;
        return true;
    }};
    // Apply compact Grounding only to a physical arrival on the mapped sink.
    // Called by TraceRouteForward for candidate terminal DSTs in case321().
    endpoints.terminal_tiles = targets;
    if (mapped)
        endpoints.sink_probe_mode = RouteEndpoints::SinkProbeMode::mapped_grounding;
    endpoints.approach = [&](Tile &tile, CBNodeNameType, int, std::vector<Wire> &)
    {
        if (pnr::withinSearchWindow(tile.coord, sink, ROUTE_DIRECTION_SWITCH_DISTANCE))
        {
            tried_reverse = true;
            return RouteEndpoints::ApproachResult::failed;
        }
        reversed_outside_window = true;
        return RouteEndpoints::ApproachResult::continue_trace;
    };
    // Exhaust the reverse Grounding probe at both candidate DSTs near the sink.
    // Called by TraceRouteForward when the Forward path reaches the switch window.

    pnr::TraceRouteForward trace;
    trace.docking = &endpoints;
    trace.engine = Engine::moving_destination;
    trace.max_hops = 4;
    require(trace.run(&mesh.tile(driver), CB_NODE_LOCAL, output_local, sink),
            "Moving discarded the last direct JUMP after the reverse Grounding probe failed");
    require(tried_reverse, "the reachable relay did not try reverse Grounding");
    require(tried_unmapped == !mapped && reversed_outside_window == !mapped,
            "the Forward trace applied the wrong limits to the Grounding callbacks");
    trace.fragments.insert(trace.fragments.begin(), expected.front());
    expectPath(trace.fragments, expected);
    mesh.store(task, std::move(trace.fragments));
    mesh.audit();
}
// Allow the exact last direct JUMP and skip longer continuations after a failed reverse probe.
// Called by case321() with general and mapped Grounding callbacks.

void case321()
{
    checkDirectGrounding(false);
    checkDirectGrounding(true);
}
// Check that filtering unnecessary probes preserves the same final JUMP.
// Called by runRoutingEngineRegression() for 3.21_forward_checks_direct_grounding_after_reverse_probe.

} // namespace routing_engines
