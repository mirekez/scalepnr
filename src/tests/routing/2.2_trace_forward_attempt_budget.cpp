#include "Mesh.h"
#include "LocalSearch.h"
#include "FastSearch.h"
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
    const Coord source{1, 1}, relay{5, 3}, alternate{2, 8}, sink{9, 7};
    auto task = connection(mesh, source, sink);
    task.net_name = "trace_with_expired_budget";
    auto requester = connection(mesh, {1, 8}, {9, 8});
    requester.net_name = "enclosing_budget_request";
    Route expected{mesh.pin(source, output_local, true),
                   mesh.jump(source, relay, output_local, landing_node, 0, true),
                   mesh.jump(relay, sink, landing_node)};
    Route alternate_path{mesh.jump(alternate, sink, output_local, landing_node, 0, true)};
    Route terminal;
    mesh.ground(terminal, sink, landing_node);
    expected.insert(expected.end(), terminal.begin(), terminal.end());
    alternate_path.insert(alternate_path.end(), terminal.begin(), terminal.end());
    mesh.finalize();

    pnr::Docking docking;
    size_t sink_probes = 0;
    bool delay_relay = true, delay_grounding = false;
    bool cancel_on_relay = false, stage_cancelled = false;
    const std::function<bool()> cancelled = [&] { return stage_cancelled; };
    docking.search_cancel = &cancelled;
    docking.sink = [&](Tile &tile, int dst, bool, Route &input)
    {
        if (tile.coord == relay && delay_relay)
        {
            std::this_thread::sleep_for(1100ms);
            stage_cancelled = cancel_on_relay;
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
        std::this_thread::sleep_for(1100ms);
        require(!mesh.router.routeStageSearchCancelled(), "Moving inherited an elapsed-time budget");
        require(!trace.run(&mesh.tile(source), CB_NODE_LOCAL, output_local, sink, 0),
                "trace continued across the relay after the root deadline");
        require(trace.timed_out && !trace.cancelled && !trace.budget_exhausted && trace.expanded > 0,
                "root expiration was lost or reported as state exhaustion");
        require(trace.fragments.empty() && sink_probes == 0,
                "timed-out trace reached the terminal or retained a prefix");
        delay_relay = false;
        require(trace.run(&mesh.tile(source), CB_NODE_LOCAL, output_local, sink, 0) &&
                    !trace.timed_out && !trace.cancelled && sink_probes == 1,
                "a new search root inherited the previous timeout");
        const auto reports = [&](std::string_view route, std::string_view operation)
        {
            return std::ranges::count_if(mesh.router.failure_decisions, [&](const std::string &line)
            {
                return line.contains("ROUTE_SEARCH_TIMEOUT_TASK") && line.contains(route) &&
                       line.contains(operation) && line.contains("process_cpu_ms=");
            });
        };
        require(reports(task.net_name, "active trace") == 1,
                "expiration lost or repeated the active trace's CPU record");
        require(reports(requester.net_name, "outer request") == 1,
                "expiration lost or repeated the enclosing request's CPU record");
    }

    delay_grounding = true;
    require(!trace.run(&mesh.tile(source), CB_NODE_LOCAL, output_local, sink, 0),
            "trace accepted Grounding after the root deadline");
    require(trace.timed_out && !trace.cancelled && trace.fragments.empty() && sink_probes == 2,
            "an expired Grounding retained fragments or failed to cancel");

    delay_grounding = false;
    delay_relay = true;
    const pnr::RouteStartNodes starts{
        {&mesh.tile(source), output_local, CB_NODE_LOCAL},
        {&mesh.tile(alternate), output_local, CB_NODE_LOCAL}};
    const auto scan = [&]
    {
        return pnr::routeForwardToPlacement(starts, docking, 64, nullptr, {}, sink,
            nullptr, nullptr, {}, pnr::RouteSearchEngine::moving_destination, 8, true);
    };
    // Run ordered Moving anchors with one state allowance and separate elapsed timers.
    // Called for the retry and the stage cancellation control.
    const auto second = scan();
    require(second.success && second.anchor == 1 && !second.cancelled && sink_probes == 3,
            "Moving skipped the second anchor after the first root's elapsed timeout");
    expectPath(second.fragments, alternate_path);
    mesh.audit();

    cancel_on_relay = true;
    const auto stopped_scan = scan();
    require(!stopped_scan.success && stopped_scan.cancelled && stopped_scan.anchor == 0 &&
                sink_probes == 3,
            "Moving tried another anchor after stage cancellation");

    auto &crossbar = *mesh.tile(sink).cb_type;
    const auto slow_local = [](pnr::LocalPath)
    {
        std::this_thread::sleep_for(1100ms);
        return true;
    };
    require(!pnr::localSearch(crossbar, pnr::LocalSearchDirection::input,
                input_local, landing_node, {}, slow_local),
            "LOCAL search accepted a result after its root deadline");
    require(pnr::localSearch(crossbar, pnr::LocalSearchDirection::input,
                input_local, landing_node).has_value(),
            "a new LOCAL search inherited the previous timeout");

    bool delay_typed = true;
    const auto visit_typed = [&](const pnr::TypedGroundingPath &path)
    {
        if (path.node.type != CB_NODE_DST)
            return pnr::SearchStep::expand;
        if (delay_typed)
            std::this_thread::sleep_for(1100ms);
        return pnr::SearchStep::done;
    };
    const pnr::TypedGroundingSearch endpoint{sink, 0, nullptr, visit_typed,
        [](const pnr::TypedGroundingPath &, const pnr::BackwardTerminalNode &) { return true; },
        [](const pnr::TypedGroundingPath &) {}, false};
    const pnr::TypedGroundingPath root{{&mesh.tile(sink), CB_NODE_LOCAL, input_local}, nullptr};
    require(!pnr::fastSearch(endpoint, root), "typed endpoint search accepted a result after its root deadline");
    delay_typed = false;
    require(pnr::fastSearch(endpoint, root), "a new typed endpoint search inherited the previous timeout");

    mesh.audit();
    mesh.router.complete_routes_only = true;
    require(mesh.router.routeNetTask(task), "a fresh routing attempt inherited the expired deadline");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Verify independent transit, typed endpoint and LOCAL timeouts, including active-task attribution.
// Called by runRoutingEngineRegression() for 2.2_trace_forward_attempt_budget.

} // namespace routing_engines
