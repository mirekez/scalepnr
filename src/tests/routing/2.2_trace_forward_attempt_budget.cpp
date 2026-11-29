#include "Mesh.h"
#include "LocalSearch.h"
#include "FullSearch.h"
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
    const Coord source{1, 1}, relay{5, 3}, alternate{1, 7}, sink{9, 7};
    auto task = connection(mesh, source, sink);
    task.net_name = "trace_with_expired_budget";
    auto requester = connection(mesh, {1, 8}, {9, 8});
    requester.net_name = "enclosing_budget_request";
    Route expected{mesh.pin(source, output_local, true),
                   mesh.jump(source, relay, output_local, landing_node, 0, true),
                   mesh.jump(relay, sink, landing_node)};
    Route terminal;
    mesh.ground(terminal, sink, landing_node);
    const auto alternate_jump = mesh.jump(alternate, sink, output_local, landing_node, 1, true);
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
        std::this_thread::sleep_for(1100ms);
        require(!mesh.router.routeStageSearchCancelled(), "Moving inherited an elapsed-time budget");
        require(!trace.run(&mesh.tile(source), CB_NODE_LOCAL, output_local, sink, 0),
                "trace continued across the relay after the root deadline");
        require(trace.cancelled && trace.timed_out && !trace.budget_exhausted && trace.expanded > 0,
                "root expiration was lost or reported as state exhaustion");
        require(trace.fragments.empty() && sink_probes == 0,
                "timed-out trace reached the terminal or retained a prefix");
        delay_relay = false;
        require(trace.run(&mesh.tile(source), CB_NODE_LOCAL, output_local, sink, 0) &&
                    !trace.cancelled && !trace.timed_out && sink_probes == 1,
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
    require(trace.cancelled && trace.timed_out && trace.fragments.empty() && sink_probes == 2,
            "an expired Grounding retained fragments or failed to cancel");

    delay_grounding = false;
    delay_relay = true;
    const pnr::RouteStartNodes starts{
        {&mesh.tile(source), output_local, CB_NODE_LOCAL},
        {&mesh.tile(alternate), output_local, CB_NODE_LOCAL}};
    const auto placement = pnr::routeForwardToPlacement(
        starts, docking, 32, nullptr, {}, sink);
    require(placement.success && !placement.cancelled && placement.anchor == 1 &&
                !placement.fragments.empty() && placement.fragments.front().jump == alternate_jump.jump,
            "an expired anchor prevented Moving from trying the next search root");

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

    bool delay_full = true;
    const auto visit_typed = [&](const pnr::TypedGroundingPath &path)
    {
        if (path.node.type != CB_NODE_DST)
            return pnr::SearchStep::full;
        if (delay_full)
            std::this_thread::sleep_for(1100ms);
        return pnr::SearchStep::done;
    };
    const pnr::TypedGroundingSearch full{sink, 0, nullptr, visit_typed,
        [](const pnr::TypedGroundingPath &, const pnr::BackwardTerminalNode &) { return true; },
        [](const pnr::TypedGroundingPath &) {}, false};
    const pnr::TypedGroundingPath root{{&mesh.tile(sink), CB_NODE_LOCAL, input_local}, nullptr};
    require(!pnr::fullSearch(full, root), "full search accepted a result after its root deadline");
    delay_full = false;
    require(pnr::fullSearch(full, root), "a new full search inherited the previous timeout");

    mesh.audit();
    mesh.router.complete_routes_only = true;
    require(mesh.router.routeNetTask(task), "a fresh routing attempt inherited the expired deadline");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Verify independent fast, full and LOCAL timeouts and the next Moving anchor after one expires.
// Called by runRoutingEngineRegression() for 2.2_trace_forward_attempt_budget.

} // namespace routing_engines
