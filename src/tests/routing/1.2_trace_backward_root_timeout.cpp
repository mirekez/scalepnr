#include "ElapsedClock.h"
#include "Mesh.h"

#include <chrono>
#include <thread>

namespace routing_engines
{

void case12RootTimeout()
{
    using namespace fpga;
    using namespace std::chrono_literals;
    Mesh mesh;
    const Coord slow{1, 3}, alternate{9, 4}, sink{9, 3};
    auto task = connection(mesh, alternate, sink);
    const auto slow_jump = mesh.jump(slow, sink, output_local, landing_node, 0, true);
    constexpr int alternate_dst = 1;
    Route expected{mesh.pin(alternate, output_local, true),
                   mesh.jump(alternate, sink, output_local, alternate_dst, 0, true)};
    mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_LOCAL, input_local);
    mesh.ground(expected, sink, alternate_dst);
    mesh.finalize();

    bool delay_slow = true, cancel_on_slow = false, stage_cancelled = false;
    size_t slow_probes = 0, alternate_probes = 0;
    const auto wait_past_search_limit = []
    {
        const auto deadline = scalepnr::ElapsedClock::now() + 1100ms;
        while (scalepnr::ElapsedClock::now() < deadline)
            std::this_thread::yield();
    };
    // Keep a probe active longer than one search timer.
    // Called by the ordinary Takeoff and Moving placement cases.
    // Check the steady clock after each yield so the delay is independent of wakeup time.
    const auto search = [&](Engine engine = Engine::trace_backward,
                            const pnr::RouteEndpoints::PlacementAllowed &placement = {})
    {
        auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
        return pnr::traceBackwardToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local, slow, index,
            [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
            {
                choice.local = output_local;
                if (tile.coord == slow && src == slow_jump.jump)
                {
                    ++slow_probes;
                    if (delay_slow)
                        wait_past_search_limit();
                    stage_cancelled = cancel_on_slow;
                    return delay_slow || cancel_on_slow;
                }
                if (tile.coord != alternate || src != expected[1].jump)
                    return false;
                ++alternate_probes;
                return true;
            },
            [&] { return stage_cancelled; }, nullptr, nullptr, 1, placement, engine);
    };
    // Trace two Grounding ingresses with separate timers and expansion allowances.
    // Called by case12RootTimeout() for ordinary and Moving traces.

    bool timed_out = false;
    try
    {
        (void)search();
    }
    catch (const std::runtime_error &error)
    {
        timed_out = std::string_view(error.what()).starts_with("routing failed: search timeout");
    }
    require(timed_out && slow_probes == 1 && alternate_probes == 0,
            "a reverse search timeout let the next Grounding ingress run");
    require(!mesh.tile(sink).isPinNodeLeased(input_local) &&
            !mesh.tile(sink).cb.dst_busy.nodes.testBit(landing_node),
            "the throwing search kept its active leases");

    delay_slow = false;
    cancel_on_slow = true;
    const auto stopped = search();
    require(stage_cancelled && !stopped.success && stopped.fragments.empty() &&
                slow_probes == 2 && alternate_probes == 0,
            "stage cancellation allowed another Grounding ingress to start");

    stage_cancelled = cancel_on_slow = false;
    const auto recovered = search();
    require(recovered.success && recovered.source_tile == &mesh.tile(alternate),
            "an independent search failed after the earlier exception");

    delay_slow = true;
    bool delayed_placement = false;
    const auto moving = search(Engine::moving_trunk, [&](Tile &tile)
    {
        if (tile.coord == slow && !delayed_placement)
        {
            delayed_placement = true;
            wait_past_search_limit();
        }
        return true;
    });
    require(delayed_placement && moving.success && moving.source_tile == &mesh.tile(slow),
            "Moving did not finish the Takeoff after its nested placement probes");

    Route complete{expected.front()};
    complete.insert(complete.end(), recovered.fragments.begin(), recovered.fragments.end());
    mesh.store(task, std::move(complete));
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Verify reverse root timeouts, cancellation and the independent Moving probes.
// Called by runRoutingEngineRegression() for 1.2_trace_backward_root_timeout.

} // namespace routing_engines
