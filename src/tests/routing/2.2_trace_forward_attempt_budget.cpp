#include "Mesh.h"
#include "RouteNetBudget.h"
#include "TraceRouteForward.h"

#include <chrono>
#include <thread>

namespace routing_engines
{

// Verify that a recursive trace stops at its attempt deadline and a fresh attempt can route.
// Called by runRoutingEngineRegression() for 2.2_trace_forward_attempt_budget.
void case22AttemptBudget()
{
    using namespace fpga;
    using namespace std::chrono_literals;
    Mesh mesh;
    const Coord source{1, 1}, relay{5, 3}, sink{9, 7};
    auto task = connection(mesh, source, sink);
    Route expected{mesh.pin(source, output_local, true),
                   mesh.jump(source, relay, output_local, landing_node, 0, true),
                   mesh.jump(relay, sink, landing_node)};
    Route terminal;
    mesh.ground(terminal, sink, landing_node);
    expected.insert(expected.end(), terminal.begin(), terminal.end());
    mesh.finalize();

    pnr::Docking docking;
    size_t sink_probes = 0;
    docking.sink = [&](Tile &tile, int dst, bool, Route &input)
    {
        if (tile.coord == relay)
        {
            std::this_thread::sleep_for(1100ms);
            return false;
        }

        if (tile.coord != sink || dst != landing_node)
            return false;
        ++sink_probes;
        input = terminal;
        return true;
    };

    pnr::TraceRouteForward trace;
    trace.docking = &docking;
    {
        pnr::RouteNetBudget attempt;
        docking.net_budget = &attempt;
        require(!pnr::RouteNetBudget::expired(&attempt), "the dispatcher started the timer before recursive search");
        require(!trace.run(&mesh.tile(source), CB_NODE_LOCAL, output_local, sink, 0),
                "trace continued across the relay after the attempt deadline");
        require(trace.cancelled && !trace.budget_exhausted && pnr::RouteNetBudget::timedOut(&attempt),
                "time expiration was lost or reported as state exhaustion");
        require(trace.fragments.empty() && sink_probes == 0,
                "timed-out trace reached the terminal or retained a prefix");
        require(!trace.run(&mesh.tile(source), CB_NODE_LOCAL, output_local, sink, 0) &&
                    trace.cancelled && trace.expanded == 0,
                "a fallback renewed the attempt timer");
        docking.net_budget = nullptr;
    }

    mesh.audit();
    mesh.router.complete_routes_only = true;
    require(mesh.router.routeNetTask(task), "a fresh routing attempt inherited the expired deadline");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}

} // namespace routing_engines
