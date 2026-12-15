#include "Mesh.h"
#include "TraceRouteForward.h"

#include <chrono>
#include <sstream>
#include <thread>

namespace routing_engines
{
namespace
{

void checkPlacementTimer(bool marked, bool log_decisions)
{
    using namespace fpga;
    using namespace std::chrono_literals;
    Mesh mesh;
    constexpr Coord source{1, 4}, sink{6, 4};
    const auto task = connection(mesh, source, sink);
    const auto expected = mesh.line({source, sink});
    mesh.finalize();
    auto &driver = mesh.tile(source);
    const int departure = expected[1].jump;
    if (marked)
        driver.cb.src_deadend.nodes.setBit(departure);

    pnr::RouteEndpoints endpoints{[&](Tile &tile, int dst, bool reuse_dst, Route &terminal)
    {
        if (tile.coord != sink || !pnr::targetDstCanEnterPin(tile, dst, NodeMask{0, 1} << input_local, reuse_dst))
            return false;
        terminal.assign(expected.end() - 2, expected.end());
        return true;
    }};
    // Finish at the exact available input LOCAL on the candidate Crossbar.
    // Passed to RouteEndpoints as the Moving Grounding callback.
    endpoints.sink_probe_mode = pnr::RouteEndpoints::SinkProbeMode::nested;
    endpoints.inspect_ineligible_arrivals = marked;
    bool delayed = false;
    endpoints.placement_allowed = [&](Tile &tile)
    {
        if (tile.coord != sink)
            return false;
        if (!delayed)
        {
            delayed = true;
            std::this_thread::sleep_for(1100ms);
        }
        return true;
    };
    // Simulate a packing check that lasts longer than one routing root.
    // Passed to RouteEndpoints as the landing eligibility callback.

    std::ostringstream decisions;
    auto traced = pnr::routeForwardToPlacement(
        {{&driver, output_local, CB_NODE_LOCAL}}, endpoints, 32,
        log_decisions ? &decisions : nullptr, {}, sink, nullptr, nullptr, {},
        Engine::moving_destination);
    require(delayed && traced.success,
            "the Moving trace lost its free JUMP after checking packing at the landing");
    traced.fragments.insert(traced.fragments.begin(), expected.front());
    mesh.store(task, std::move(traced.fragments));
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Keep the Forward root budget while Moving checks a legal landing placement.
// Called by case23LandingPlacementTimer() with marked and ordinary SRCs.

} // namespace

void case23LandingPlacementTimer()
{
    checkPlacementTimer(true, false);
    checkPlacementTimer(false, false);
    checkPlacementTimer(false, true);
}
// Check placement time at a marked JUMP and during terminal admission.
// Called by runRoutingEngineRegression() for 2.3_trace_forward_landing_placement_timer.

} // namespace routing_engines
