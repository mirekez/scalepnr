#include "Mesh.h"
#include "RouteNetBudget.h"
#include "TraceRouteForward.h"

#include <chrono>
#include <thread>

namespace routing_engines
{

void case22AttemptBudget()
{
    using namespace fpga;
    using namespace std::chrono_literals;
    Mesh mesh;
    const Coord source{1, 1}, relay{5, 3}, sink{9, 7};
    auto task = connection(mesh, source, sink);
    task.net_name = "trace_with_expired_budget";
    auto requester = connection(mesh, {1, 8}, {9, 8});
    requester.net_name = "enclosing_budget_request";
    Route expected{mesh.pin(source, output_local, true),
                   mesh.jump(source, relay, output_local, landing_node, 0, true),
                   mesh.jump(relay, sink, landing_node)};
    Route terminal;
    mesh.ground(terminal, sink, landing_node);
    expected.insert(expected.end(), terminal.begin(), terminal.end());
    mesh.finalize();

    pnr::Docking docking;
    size_t sink_probes = 0;
    bool delay_relay = true, delay_grounding = false;
    docking.sink = [&](Tile &tile, int dst, bool, Route &input)
    {
        if (tile.coord == relay && delay_relay)
        {
            std::this_thread::sleep_for(1100ms);
            return false;
        }

        if (tile.coord != sink || dst != landing_node)
            return false;
        ++sink_probes;
        if (delay_grounding)
            std::this_thread::sleep_for(1100ms);
        input = terminal;
        return true;
    };

    pnr::TraceRouteForward trace;
    trace.docking = &docking;
    {
        pnr::RouteDesign::BlockingRouteRepair attempt(mesh.router, requester, true);
        pnr::route_detail::TaskCongestionDiagnostic enclosing(mesh.router, requester, "outer request");
        pnr::route_detail::TaskCongestionDiagnostic active(mesh.router, task, "active trace");
        auto *budget = mesh.router.netSearchBudget();
        docking.net_budget = budget;
        require(!pnr::RouteNetBudget::expired(budget), "the dispatcher started the timer before recursive search");
        require(!trace.run(&mesh.tile(source), CB_NODE_LOCAL, output_local, sink, 0),
                "trace continued across the relay after the attempt deadline");
        require(trace.cancelled && !trace.budget_exhausted && pnr::RouteNetBudget::timedOut(budget),
                "time expiration was lost or reported as state exhaustion");
        require(trace.fragments.empty() && sink_probes == 0,
                "timed-out trace reached the terminal or retained a prefix");
        require(!trace.run(&mesh.tile(source), CB_NODE_LOCAL, output_local, sink, 0) &&
                    trace.cancelled && trace.expanded == 0,
                "a fallback renewed the attempt timer");
        const auto reports = [&](std::string_view route, std::string_view operation)
        {
            return std::ranges::count_if(mesh.router.failure_decisions, [&](const std::string &line)
            {
                return line.contains("NET_BUDGET_TASK") && line.contains(route) &&
                       line.contains(operation) && line.contains("process_cpu_ms=");
            });
        };
        require(reports(task.net_name, "active trace") == 1,
                "expiration lost or repeated the active trace's CPU record");
        require(reports(requester.net_name, "outer request") == 1,
                "expiration lost or repeated the enclosing request's CPU record");
        docking.net_budget = nullptr;
    }

    delay_relay = false;
    delay_grounding = true;
    {
        pnr::RouteNetBudget budget;
        docking.net_budget = &budget;
        require(!trace.run(&mesh.tile(source), CB_NODE_LOCAL, output_local, sink, 0),
                "trace accepted Grounding after the attempt deadline");
        require(trace.cancelled && pnr::RouteNetBudget::timedOut(&budget) &&
                    trace.fragments.empty() && sink_probes == 1,
                "an expired Grounding retained fragments or failed to cancel");
        docking.net_budget = nullptr;
    }

    mesh.audit();
    mesh.router.complete_routes_only = true;
    require(mesh.router.routeNetTask(task), "a fresh routing attempt inherited the expired deadline");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Verify trace timeout, CPU attribution before unwinding, and fresh routing after expiration.
// Called by runRoutingEngineRegression() for 2.2_trace_forward_attempt_budget.

} // namespace routing_engines
