#include "ElapsedClock.h"
#include "Mesh.h"
#include "LocalSearch.h"
#include "FastSearch.h"
#include "RouteSearchBudget.h"
#include "TraceRouteForward.h"

#include <chrono>
#include <thread>

namespace routing_engines
{

// Check renewal at search roots, independent search timeouts and attribution of connection failures.
// Called by runRoutingEngineRegression() for 2.2_trace_forward_attempt_budget.
void case22AttemptBudget()
{
    using namespace fpga;
    using namespace std::chrono_literals;
    // Keep the caller active beyond the deadline under test.
    // Called by the connection, root, nested, LOCAL and typed timeout probes in case22AttemptBudget().
    // A steady-clock check after each yield avoids relying on a host sleep wakeup.
    const auto wait_past_deadline = [](std::chrono::milliseconds allowance = 1s)
    {
        const auto deadline = scalepnr::ElapsedClock::now() + allowance + 100ms;
        while (scalepnr::ElapsedClock::now() < deadline)
            std::this_thread::yield();
    };

    Mesh mesh;
    const Coord source{1, 1}, relay{5, 3}, alternate{2, 8}, sink{9, 7};
    auto task = connection(mesh, source, sink);
    task.net_name = "trace_with_expired_budget";
    auto requester = connection(mesh, {1, 8}, {9, 8});
    requester.net_name = "enclosing_budget_request";
    Route expected{mesh.pin(source, output_local, true),
                   mesh.jump(source, relay, output_local, anchor_node, 0, true),
                   mesh.jump(relay, sink, anchor_node)};
    Route alternate_path{mesh.jump(alternate, sink, output_local, anchor_node, 0, true)};
    Route terminal;
    mesh.ground(terminal, sink, anchor_node);
    expected.insert(expected.end(), terminal.begin(), terminal.end());
    alternate_path.insert(alternate_path.end(), terminal.begin(), terminal.end());
    mesh.finalize();

    // The occupied Takeoff can finish a child move while committing the requester.
    auto &busy = mesh.tile(source).cb.src_busy.nodes;
    busy.setBit(expected[1].jump);
    Route prefix;
    size_t takeoff_work = 32;
    // Simulate a child that completes under the enclosing connection deadline.
    // Called by TraceRouteForward::visitAllFastForward() after releasing its temporary leases.
    const auto finish_child = [&](std::span<const Wire>)
    {
        wait_past_deadline();
        return true;
    };
    require(pnr::visitTakeoff(pnr::TakeoffNearby{
        .anchor = {mesh.tile(source), NodeMask{0, 1} << output_local,
         mesh.tile(relay), anchor_node, prefix, takeoff_work},
        .occupied_takeoff = [&](const Wire &jump, bool) { return jump.jump == expected[1].jump; },
        .max_hops = 1,
        .finish_prefix = finish_child}) && prefix.size() == 1,
        "the occupied Takeoff charged its child move to the LOCAL search");
    busy.clearBit(expected[1].jump);

    pnr::RouteEndpoints docking;
    size_t sink_probes = 0;
    bool delay_relay = true, delay_landing = false;
    bool cancel_on_relay = false, stage_cancelled = false;
    const std::function<bool()> cancelled = [&] { return stage_cancelled; };
    docking.search_cancel = &cancelled;
    docking.sink = [&](Tile &tile, int dst, bool, Route &input)
    {
        if (tile.coord == relay && delay_relay)
        {
            if (!cancel_on_relay)
                wait_past_deadline();
            stage_cancelled = cancel_on_relay;
            return false;
        }

        if (tile.coord != sink || dst != anchor_node)
            return false;
        ++sink_probes;
        if (delay_landing)
            wait_past_deadline();
        input = terminal;
        return true;
    };

    // Recognize the hard error from the elapsed connection or search deadline.
    // Called by the connection, forward, Moving, LOCAL and typed search cases below.
    const auto expect_timeout = [](auto &&search, std::string_view reason = "routing failed: search timeout")
    {
        try
        {
            search();
        }
        catch (const std::runtime_error &error)
        {
            return std::string_view(error.what()).starts_with(reason);
        }

        return false;
    };

    pnr::TraceRouteForward trace;
    trace.docking = &docking;
    const auto run = [&] { return trace.visitForward(&mesh.tile(source), CB_NODE_LOCAL, output_local, sink, 0); };
    {
        using Budget = pnr::RouteSearchBudget;
        const auto allowance = std::chrono::seconds(Budget::Connection::timeoutSeconds());
        Budget::Connection connection_timer([](void *) {}, nullptr);
        const auto initial_deadline = Budget::Clock::now() + allowance;
        std::this_thread::sleep_for(1ms);
        delay_relay = false;
        require(run() && !Budget::expiredAt(initial_deadline),
                "the forward root inherited the connection's original deadline");
        const auto forward_deadline = Budget::Clock::now() + allowance;
        std::this_thread::sleep_for(1ms);
        require(pnr::findLocalPinPath(*mesh.tile(sink).cb_type, pnr::LocalSearchDirection::input,
                    input_local, anchor_node).has_value() && !Budget::expiredAt(forward_deadline),
                "the LOCAL root inherited the forward root's connection deadline");

        Budget backward("fastSearchBackward");
        Budget::enterExpansion(&backward, true, 0);
        const auto backward_deadline = Budget::Clock::now() + allowance;
        std::this_thread::sleep_for(1ms);
        Budget::enterExpansion(&backward, false, 16);
        Budget::enterExpansion(&backward, true, 32);
        require(expect_timeout([&] { Budget::expiredAt(backward_deadline); },
                               "routing failed: connection timeout"),
                "a recursive expansion or STEP retry extended the connection deadline");
        sink_probes = 0;
        delay_relay = true;
    }
    {
        pnr::RouteDesign::ActiveRouteRequest attempt(mesh.router, requester, true);
        pnr::route_detail::TaskCongestionDiagnostic enclosing(mesh.router, requester, "outer request");
        pnr::route_detail::TaskCongestionDiagnostic active(mesh.router, task, "active trace");
        wait_past_deadline(std::chrono::seconds(pnr::RouteSearchBudget::Connection::timeoutSeconds()));
        require(expect_timeout(run, "routing failed: connection timeout") && sink_probes == 0 &&
                    mesh.router.route_stage_failed,
                "the expired connection reached a sink probe or failed without aborting");
        const auto reports = [&](std::string_view route, std::string_view operation)
        {
            return std::ranges::count_if(mesh.router.failure_decisions, [&](const std::string &line)
            {
                return line.contains("ROUTE_CONNECTION_TIMEOUT_TASK") && line.contains(route) &&
                       line.contains(operation) && line.contains("process_cpu_ms=");
            });
        };
        require(reports(task.net_name, "active trace") == 1,
                "expiration lost or repeated the active trace's CPU record");
        require(reports(requester.net_name, "outer request") == 1,
                "expiration lost or repeated the enclosing request's CPU record");
    }

    delay_relay = false;
    delay_landing = true;
    require(expect_timeout(run) && sink_probes == 1,
            "trace accepted Landing after the root deadline");

    docking.sink_probe_mode = pnr::RouteEndpoints::SinkProbeMode::nested;
    delay_relay = true;
    delay_landing = false;
    sink_probes = 0;
    require(run() && sink_probes == 1,
            "time in a nested Moving probe expired its parent forward trace");
    expectPath(trace.fragments, expected);
    docking.sink_probe_mode = pnr::RouteEndpoints::SinkProbeMode::simple;

    delay_landing = false;
    delay_relay = true;
    const pnr::RouteStartNodes starts{
        {&mesh.tile(source), output_local, CB_NODE_LOCAL},
        {&mesh.tile(alternate), output_local, CB_NODE_LOCAL}};
    // Run ordered Moving anchors and distinguish search timeout from stage cancellation.
    // Called for the timeout and the stage cancellation control.
    const auto scan = [&]
    {
        return pnr::visitForwardToPlacement(starts, docking, 64, nullptr, {}, sink,
            nullptr, nullptr, {}, pnr::RouteSearchEngine::moving_destination, 8, true);
    };
    require(expect_timeout(scan) && sink_probes == 1,
            "Moving tried the second anchor after a search timeout");

    cancel_on_relay = true;
    docking.approach = [&](Tile &, CBNodeNameType, int, Route &)
    {
        return stage_cancelled ? pnr::RouteEndpoints::ApproachResult::failed
                               : pnr::RouteEndpoints::ApproachResult::continue_trace;
    };
    const auto stopped_scan = scan();
    require(!stopped_scan.success && stopped_scan.cancelled && stopped_scan.anchor == 0 &&
                sink_probes == 1,
            "Moving tried another anchor after stage cancellation");

    auto &crossbar = *mesh.tile(sink).cb_type;
    const auto slow_local = [&](pnr::LocalPath)
    {
        wait_past_deadline();
        return true;
    };
    require(expect_timeout([&] { pnr::visitAllLocalPinPaths(crossbar, pnr::LocalSearchDirection::input,
                input_local, anchor_node, {}, slow_local); }),
            "LOCAL search accepted a result after its root deadline");
    require(pnr::findLocalPinPath(crossbar, pnr::LocalSearchDirection::input,
                input_local, anchor_node).has_value(),
            "a new LOCAL search inherited the previous timeout");

    bool delay_typed = true;
    const auto visit_typed = [&](const pnr::LocalNodePath &path)
    {
        if (path.node.type != CB_NODE_DST)
            return pnr::SearchStep::expand;
        if (delay_typed)
            wait_past_deadline();
        return pnr::SearchStep::done;
    };
    const pnr::LocalPathSearch endpoint{visit_typed,
        [](const pnr::LocalNodePath &, const pnr::LocalSearchNode &) { return true; },
        [](const pnr::LocalNodePath &) {}, false};
    const pnr::LocalNodePath root{{&mesh.tile(sink), CB_NODE_LOCAL, input_local}, nullptr};
    require(expect_timeout([&] { pnr::visitAllLocalBackward(pnr::LocalPinWalk{endpoint, root}); }),
            "typed endpoint search accepted a result after its root deadline");
    delay_typed = false;
    require(pnr::visitAllLocalBackward(pnr::LocalPinWalk{endpoint, root}), "a new typed endpoint search inherited the previous timeout");
    auto nested_endpoint = endpoint;
    nested_endpoint.dst_callback_runs_nested_search = true;
    delay_typed = true;
    require(pnr::visitAllLocalBackward(pnr::LocalPinWalk{nested_endpoint, root}),
            "the typed ingress timer counted a separate backward trace");

    mesh.audit();
    mesh.router.route_stage_failed = false;
    mesh.router.complete_routes_only = true;
    require(mesh.router.routeNetTask(task), "a fresh routing attempt inherited the expired deadline");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}

} // namespace routing_engines
