#include "ElapsedClock.h"
#include "Mesh.h"
#include "MovingLimits.h"
#include "RegBunch.h"
#include "RouteDump.h"
#include "RouteTaskObserver.h"
#include "RouteTaskTiming.h"
#include "on_return.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <iterator>
#include <optional>
#include <streambuf>
#include <thread>

namespace routing_engines
{
namespace
{

// Expire the routing stage on a selected Moving trace event.
// Called by checkDeadlineAfterPublishedMove(), checkDeadlineOnNestedOutput(),
// and checkDeadlineDuringPlacement().
class ExpireOnMovingTrace : public std::streambuf
{
public:
    enum class Trigger { nested_task, placement_anchor, fixed_retrace_end };

private:
    pnr::RouteDesign &router;
    std::streambuf *previous;
    std::string_view connection_name;
    Trigger trigger;
    bool folded_sink = false;
    std::string trace_line;

public:
    bool expired = false;
    bool transit_after_expiration = false;

    // Observe the existing trace stream while the regression runs.
    // Called by checkDeadlineAfterPublishedMove(), checkDeadlineOnNestedOutput(),
    // and checkDeadlineDuringPlacement().
    explicit ExpireOnMovingTrace(pnr::RouteDesign &route,
                                 std::string_view connection_name,
                                 Trigger trigger)
        : router(route), previous(std::cout.rdbuf(this)),
          connection_name(connection_name), trigger(trigger) {}

    // Leave the current output stream in place for the rest of the runner.
    // Called on scope exit in the connection-profile fixtures.
    ~ExpireOnMovingTrace() override { std::cout.rdbuf(previous); }

private:
    // Expire the stage at the selected trace line and detect transit after expiration.
    // Called by xsputn() for anchors and observeTraceCharacter() for complete lines.
    void observeTrace(std::string_view line)
    {
        transit_after_expiration |= expired && line.starts_with("FORWARD_STATE ");
        folded_sink |= line.starts_with("FORWARD_FOLD_SINK ");
        const bool expire =
            (trigger == Trigger::nested_task && line.starts_with("TASK_TIME_BEGIN ") &&
                line.contains("phase=\"routeNetTask\"") && line.contains(connection_name)) ||
            (trigger == Trigger::placement_anchor && line.starts_with("FORWARD_ANCHOR ")) ||
            (trigger == Trigger::fixed_retrace_end && line.starts_with("FORWARD_END ") &&
                line.ends_with(" success=1") && folded_sink);
        if (expire)
        {
            expired = true;
            router.route_stage_deadline_enabled = true;
            router.route_stage_deadline = scalepnr::ElapsedClock::now() - std::chrono::seconds(1);
        }
    }

    // Assemble a trace line that stdout writes in several pieces.
    // Called by xsputn() and overflow() for the nested task and fixed retrace traces.
    void observeTraceCharacter(char character)
    {
        if (character == '\n')
        {
            observeTrace(trace_line);
            trace_line.clear();
        }
        else
            trace_line += character;
    }

    // Observe and forward each fragment of the selected Moving trace.
    // Called by std::cout when Moving writes a string.
    // Task timing and retrace results can arrive in pieces, so read their characters in order.
    std::streamsize xsputn(const char *data, std::streamsize size) override
    {
        const std::string_view line(data, static_cast<size_t>(size));
        if (trigger != Trigger::placement_anchor)
            for (const char character : line)
                observeTraceCharacter(character);
        else
            observeTrace(line);
        return previous->sputn(data, size);
    }

    // Observe and forward separately written timing characters.
    // Called by std::cout when writing a quoted timing field or ending a trace line.
    int_type overflow(int_type value) override
    {
        if (traits_type::eq_int_type(value, traits_type::eof()))
            return traits_type::not_eof(value);
        const char character = traits_type::to_char_type(value);
        if (trigger != Trigger::placement_anchor)
            observeTraceCharacter(character);
        return previous->sputc(character);
    }
};

enum class HeldPassOutcome { stage_cancelled, connection_expired, no_route };

// Check cancellation and a single fresh deadline after normal rejection or a held sink timeout.
// Called by case713() after the moved sink has a route to the stationary driver.
void checkDeadlineAfterPublishedMove(HeldPassOutcome outcome)
{
    const bool restart = outcome != HeldPassOutcome::stage_cancelled;
    Mesh mesh;
    const Coord source{0, 3}, old{9, 3}, selected{4, 3};
    const Coord upstream{0, 7}, driver_old{1, 6}, driver_new{4, 4};
    auto &stationary = mesh.cell(source, "trigger_driver", {{"O", true}});
    auto &sink = mesh.cell(old, "moving_sink", {{"I0", false}, {"I1", false}}, true);
    auto &driver = mesh.cell(driver_old, "moving_input", {{"I0", false}, {"O", true}}, true);
    auto &control = mesh.cell(upstream, "upstream_driver", {{"O", true}});
    stationary.outline.fixed = control.outline.fixed = true;
    mesh.packable(selected);
    mesh.packable(driver_new);

    auto &trigger = mesh.net(stationary, "O", sink, "I0", "trigger");
    auto &input = mesh.net(driver, "O", sink, "I1", "other_input");
    auto &deadline = mesh.net(control, "O", driver, "I0", "deadline_input");
    const auto trigger_task = mesh.task(trigger, stationary, sink);
    const auto driver_task = mesh.task(input, driver, sink, "I1");
    const auto nested_task = mesh.task(deadline, control, driver);

    mesh.line({source, {2, 3}, selected});
    mesh.jump(driver_old, {2, 6}, output_local, 40, 1, true);
    Route other{mesh.pin(driver_new, output_local, true),
                mesh.jump(driver_new, selected, output_local, 45, 1, true)};
    mesh.ground(other, selected, 45, secondary_local);
    mesh.line({restart ? upstream : Coord{2, 7}, driver_new});
    mesh.finalize();

    if (restart)
    {
        using pnr::route_detail::RouteTaskObserver;
        using Budget = pnr::RouteSearchBudget;
        auto &router = mesh.router;
        router.moving_stage = true;
        startMovingStageTimers(router);
        int probes = 0;
        Budget::Clock::time_point held_deadline_probe{};
        bool checked_restart = false;
        // Probe just past the original deadline in the restarted pass after either held outcome.
        // Called by TaskCongestionDiagnostic at routing call boundaries.
        const auto observe = [&](const Task &task, std::string_view operation, bool entering)
        {
            if (!entering || task.net != &input || operation != "routeNetTask")
                return;
            require(sink.coord == selected && router.routeTaskIsComplete(trigger_task),
                    "the timeout probe must see the newly placed sink and its trigger");
            if (++probes == 1)
            {
                held_deadline_probe = Budget::Clock::now() + std::chrono::seconds(Budget::Connection::timeoutSeconds());
                if (outcome == HeldPassOutcome::connection_expired)
                    Budget::expiredAt(held_deadline_probe);
            }
            else if (Budget::moving_timeout == Budget::MovingTimeoutPolicy::hard)
            {
                checked_restart = true;
                require(!Budget::expiredAt(held_deadline_probe),
                        "the child-enabled sink pass inherited the held deadline");
                require(!Budget::Connection::startChildMovePass(),
                        "a second renewal extended the outer connection");
            }
        };
        const RouteTaskObserver::Callback callback(observe);
        const auto *previous = std::exchange(RouteTaskObserver::current, &callback);
        const on_return restore([&] { RouteTaskObserver::current = previous; });
        std::string reason;
        require(router.moveSinkAndReconnect(trigger_task, nullptr, &trigger_task, &reason), reason);
        require(checked_restart && probes >= 2 && !router.route_stage_failed && sink.coord == selected && driver.coord == driver_new &&
                    router.routeTaskIsComplete(trigger_task) && router.routeTaskIsComplete(driver_task) &&
                    router.routeTaskIsComplete(nested_task), "the sink restart must finish all three connections");
        require(std::ranges::count_if(router.failure_decisions, [](const auto &event)
        {
            return event.contains("MOVING_FIRST_ATTEMPT_TIMEOUT") && event.contains("timer=connection");
        }) == (outcome == HeldPassOutcome::connection_expired ? 1 : 0),
                "only the expired held pass should report a connection timeout");
        mesh.audit();
        return;
    }

    constexpr const char *profile = "SCALEPNR_PROFILE_TASK_NET";
    std::optional<std::string> previous;
    if (const char *setting = std::getenv(profile))
        previous = setting;
    on_return restore_profile([&]
    {
        if (previous)
            setenv(profile, previous->c_str(), 1);
        else
            unsetenv(profile);
    });
    setenv(profile, "deadline_", 1);

    auto &router = mesh.router;
    router.moving_stage = true;
    ExpireOnMovingTrace expire(router, "deadline_input", ExpireOnMovingTrace::Trigger::nested_task);
    std::string reason;
    const bool complete = router.moveSinkAndReconnect(trigger_task, nullptr, &trigger_task, &reason);
    require(!complete && router.route_stage_deadline_expired && !router.route_stage_failed,
            "a nested input reported a hard failure instead of returning the expired stage: " + reason);
    require(sink.coord == old && driver.coord == driver_old,
            "deadline cancellation retained a trial endpoint placement");
    require(reason.contains("recursive input") && reason.contains(nested_task.net_name),
            "the cancelled placed probe did not return the active input connection: " + reason);
    require(!router.routeTaskIsComplete(trigger_task) && !router.routeTaskIsComplete(driver_task),
            "rollback retained trial routes to the relocated endpoints");
    require(!router.routeTaskIsComplete(nested_task), "the expired input was marked complete");
    mesh.audit();
}

// Check both active scopes and their saved deadline stack after cancellation of the output probe.
// Called by case713() after checking cancellation inside recursive Moving Trunks.
void checkDeadlineOnNestedOutput()
{
    Mesh mesh;
    const Coord source{0, 3}, old{9, 3}, selected{4, 3}, output_sink{9, 8};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(old, "moving_sink", {{"I0", false}, {"O", true}}, true);
    auto &load = mesh.cell(output_sink, "output_sink", {{"I0", false}}, true);
    driver.outline.fixed = true;
    mesh.packable(selected);
    auto &trigger = mesh.net(driver, "O", sink, "I0", "trigger");
    auto &output = mesh.net(sink, "O", load, "I0", "deadline_output");
    const auto trigger_task = mesh.task(trigger, driver, sink);
    const auto output_task = mesh.task(output, sink, load);
    mesh.line({source, {2, 3}, selected});
    const auto original = mesh.line({old, {9, 6}, output_sink});
    mesh.store(output_task, original);
    mesh.line({selected, {6, 5}, {7, 6}});
    mesh.finalize();

    constexpr const char *profile = "SCALEPNR_PROFILE_TASK_NET";
    std::optional<std::string> previous;
    if (const char *setting = std::getenv(profile))
        previous = setting;
    on_return restore_profile([&]
    {
        if (previous)
            setenv(profile, previous->c_str(), 1);
        else
            unsetenv(profile);
    });
    setenv(profile, "deadline_output", 1);

    auto &router = mesh.router;
    router.moving_stage = true;
    ExpireOnMovingTrace expire(router, "deadline_output", ExpireOnMovingTrace::Trigger::nested_task);
    std::string reason;
    const bool complete = router.moveSinkAndReconnect(trigger_task, nullptr, &trigger_task, &reason);
    require(!complete && router.route_stage_deadline_expired && !router.route_stage_failed,
            "the parent move reported completion after its output expired: " + reason);
    require(reason.contains("recursive output") && reason.contains(output_task.net_name),
            "the cancelled placed probe did not return the actual output connection to the scheduler");
    require(router.deadline_route_task && router.deadline_route_task->net_name == output_task.net_name &&
                router.deadline_route_task->to == output_task.to,
            "the deadline lost the active output when the recursive move returned");
    require(sink.coord == old && !router.routeTaskIsComplete(trigger_task),
            "deadline retained the trial destination or its trigger");
    expectPath(mesh.route(output_task), original);
    require(router.routeTaskIsComplete(output_task), "deadline lost the original output");
    require(std::ranges::any_of(router.failure_decisions, [&](const auto &event)
    {
        return event.contains("DEADLINE_TASK") &&
               event.contains("operation='routeNetTask'") &&
               event.contains(output_task.net_name) &&
               event.contains("moving_destination_expanded=0");
    }), "the deadline report omitted the active output or included its parent's search work");
    require(std::ranges::any_of(router.failure_decisions, [&](const auto &event)
    {
        return event.contains("DEADLINE_TASK") &&
               event.contains("operation='moveSinkAndReconnect'") &&
               event.contains(trigger_task.net_name) &&
               event.contains("moving_destination_expanded=") &&
               !event.contains("moving_destination_expanded=0");
    }), "the deadline report omitted the parent's completed Moving trace work");
    // Simulate cleanup after a deep move overwriting every entry in the decision ring.
    for (size_t i = 0; i < router.failure_decisions.size(); ++i)
        router.rememberFailureDecision("unwinding");
    std::ifstream trace(pnr::route_detail::failureArtifactDirectory() / "routing_failure_deadline.txt");
    const std::string calls{std::istreambuf_iterator<char>(trace), std::istreambuf_iterator<char>()};
    const auto parent = calls.find(trigger_task.net_name);
    const auto child = calls.find(output_task.net_name);
    require(calls.starts_with("DEADLINE_TASK ") && parent < child && child != std::string::npos &&
                calls.find("moving_destination_expanded=0", child) != std::string::npos,
            "the deadline file lost the outer move or the nested output after rollback");
    mesh.audit();
}

// Expire a sink placement at its first anchor or after its successful fixed retrace.
// Called by case713() to check forward cancellation and the boundary before publishing a move.
void checkDeadlineDuringPlacement(ExpireOnMovingTrace::Trigger trigger)
{
    Mesh mesh;
    const Coord source{0, 3}, old{9, 3}, selected{4, 3};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(old, "sink", {{"I0", false}}, true);
    driver.outline.fixed = true;
    mesh.packable(selected);
    auto &net = mesh.net(driver, "O", sink, "I0", "deadline_placement");
    const auto task = mesh.task(net, driver, sink);
    mesh.line({source, {2, 3}, selected});
    mesh.finalize();

    constexpr const char *debug = "SCALEPNR_DEBUG_FORWARD_NET";
    std::optional<std::string> previous;
    if (const char *setting = std::getenv(debug))
        previous = setting;
    on_return restore_debug([&]
    {
        if (previous)
            setenv(debug, previous->c_str(), 1);
        else
            unsetenv(debug);
    });
    setenv(debug, "deadline_placement", 1);

    auto &router = mesh.router;
    router.moving_stage = true;
    ExpireOnMovingTrace expire(router, "deadline_placement", trigger);
    std::string reason;
    const bool complete = router.moveSinkAndReconnect(task, nullptr, &task, &reason);
    require(expire.expired, "the fixture did not reach the selected deadline boundary");
    require(!complete && router.route_stage_deadline_expired && !router.route_stage_failed,
            "the placement trace did not return the expired stage: " + reason);
    require(!expire.transit_after_expiration,
            "the placement trace still expanded Crossbar states after the stage deadline");
    require(sink.coord == old && !router.routeTaskIsComplete(task),
            "the expired placement trace moved the sink or completed its binding");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("DEADLINE_TASK") &&
               event.contains("operation='Moving forward placement'") &&
               event.contains("complete=false");
    }), "the deadline did not identify the unfinished placement search");
    mesh.audit();
}

// Return an expired Moving destination attempt to the stage scheduler for its timeout report.
// Called by case713() to check cancellation before publishing a placement.
void checkDeadlineBeforePlacement()
{
    Mesh mesh;
    const Coord source{0, 3}, old{9, 3}, selected{4, 3};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(old, "sink", {{"I0", false}}, true);
    driver.outline.fixed = true;
    mesh.packable(selected);
    auto &net = mesh.net(driver, "O", sink, "I0", "data");
    const auto task = mesh.task(net, driver, sink);
    mesh.line({source, {2, 3}, selected});
    mesh.finalize();

    auto &router = mesh.router;
    router.preserve_routes = router.moving_stage = true;
    router.moving_focus_inst = &sink;
    router.route_todo.push_back(task);
    router.route_stage_deadline_enabled = true;
    router.route_stage_deadline = scalepnr::ElapsedClock::now() - std::chrono::seconds(1);
    std::array<pnr::route_detail::RouteStageReport, 6> reports{};
    const bool complete = router.routeMovingConnections(reports);

    require(!complete && router.route_stage_deadline_expired && !router.route_stage_failed,
            "Moving did not hand its expired search back for the stage timeout report");
    require(!router.route_deadline_diagnostics,
            "an already expired Moving stage enabled full congestion diagnostics");
    require(sink.coord == old && !router.routeTaskIsComplete(task),
            "deadline cancellation moved the sink or completed the outstanding task");
    mesh.audit();
}

// Admit two Fanouts with a deadline that expires before either can start.
// Check terminal Fanout cancellation before dispatch, with the retained trunk intact.
// Called by case713().
void checkFanoutDeadlineBeforeDispatch()
{
    Mesh mesh;
    const Coord source{1, 4}, fork{4, 4}, existing{6, 4}, left{5, 5}, right{5, 3};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &trunk_sink = mesh.cell(existing, "trunk_sink", {{"I0", false}});
    auto &first = mesh.cell(left, "first", {{"I0", false}});
    auto &second = mesh.cell(right, "second", {{"I0", false}});
    auto &net = mesh.net(driver, "O", trunk_sink, "I0", "deadline_fanout");
    mesh.net(driver, "O", first, "I0", "deadline_fanout");
    mesh.net(driver, "O", second, "I0", "deadline_fanout");
    const auto retained = mesh.task(net, driver, trunk_sink);
    const auto left_task = mesh.task(net, driver, first);
    const auto right_task = mesh.task(net, driver, second);
    const Route trunk = mesh.line({source, fork, existing});
    mesh.jump(fork, left, anchor_node);
    mesh.jump(fork, right, anchor_node);
    Route terminal;
    mesh.ground(terminal, left, anchor_node);
    terminal.clear();
    mesh.ground(terminal, right, anchor_node);

    auto &other = mesh.cell({0, 1}, "other_driver", {{"O", true}});
    auto &other_sink = mesh.cell({1, 1}, "other_sink", {{"I0", false}});
    mesh.net(other, "O", other_sink, "I0", "other");
    mesh.line({{0, 1}, {1, 1}});
    mesh.finalize();
    mesh.store(retained, trunk);
    std::list<Referable<pnr::RegBunch>> bunches;
    for (auto *sink : {&trunk_sink, &first, &second, &other_sink})
    {
        auto &bunch = bunches.emplace_back();
        bunch.reg = sink;
        bunch.size = bunch.size_comb = 1;
    }

    constexpr std::array settings{
        std::pair{"SCALEPNR_ROUTE_HEARTBEAT", "1"},
        std::pair{"SCALEPNR_PROFILE_TASK_NET", "deadline_fanout"},
        std::pair{"SCALEPNR_ROUTE_FANOUT_TIMEOUT", "0.000000001"},
    };
    std::array<std::optional<std::string>, settings.size()> previous;
    for (size_t i = 0; i < settings.size(); ++i)
    {
        const auto [name, value] = settings[i];
        if (const char *setting = std::getenv(name))
            previous[i] = setting;
        setenv(name, value, 1);
    }
    on_return restore_settings([&]
    {
        for (size_t i = 0; i < settings.size(); ++i)
            if (previous[i])
                setenv(settings[i].first, previous[i]->c_str(), 1);
            else
                unsetenv(settings[i].first);
    });

    auto &router = mesh.router;
    router.preserve_routes = true;
    std::string failure;
    try
    {
        router.routeDesign(bunches);
    }
    catch (const std::runtime_error &error)
    {
        failure = error.what();
    }
    require(router.route_stage_deadline_expired && router.route_stage_failed &&
                failure.contains("Fanouts routing timeout"),
            "dispatch did not report the expired Fanout deadline: " + failure);
    require(mesh.device.reverse_topology_ready,
            "static backward connectivity was not prepared before timed dispatch");
    require(!router.routeTaskIsComplete(left_task) && !router.routeTaskIsComplete(right_task) &&
                router.moving_destination_todo.empty() && router.moving_deferred_todo.empty() &&
                router.pending_route_todo.empty(),
            "the expired Fanout stage dispatched or parked a connection");
    expectPath(mesh.route(retained), trunk);
    mesh.audit();
}

// Expire the whole connection while its parent search is paused and the child starts a fresh search.
// Called by case713().
void checkConnectionDeadlineInNestedSearch()
{
    const std::chrono::seconds connection_timeout{pnr::RouteSearchBudget::Connection::timeoutSeconds()};
    constexpr auto early_check = std::chrono::seconds(3);
    constexpr auto deadline_margin = std::chrono::milliseconds(100);
    Mesh mesh;
    auto outer = connection(mesh, {1, 4}, {4, 4});
    auto nested = connection(mesh, {1, 6}, {4, 6});
    outer.net_name = "outer_deadline";
    nested.net_name = "nested_deadline";
    mesh.finalize();
    auto &router = mesh.router;
    {
        pnr::RouteDesign::ActiveRouteRequest request(router, outer, false);
        router.failRouting(&outer, "ordinary routing failure", fpga::CB_NODE_LOCAL,
                           -1, false, true);
        std::this_thread::sleep_for(connection_timeout + deadline_margin);
        require(!pnr::RouteSearchBudget::expired(nullptr) && !router.route_stage_failed,
                "failure reporting kept the connection clock running");
    }
    bool failed = false;
    try
    {
        pnr::RouteDesign::ActiveRouteRequest request(router, outer, false);
        pnr::RouteSearchBudget parent_search("parent search");
        pnr::RouteSearchBudget::enterSearch(&parent_search);
        const pnr::RouteSearchBudget::Pause pause(&parent_search);
        pnr::RouteDesign::ActiveRouteRequest child(router, nested, false);
        pnr::route_detail::TaskCongestionDiagnostic diagnostic(router, nested, "nested search");
        std::this_thread::sleep_for(early_check);
        require(!pnr::RouteSearchBudget::expired(nullptr), "the connection expired after only three seconds");
        std::this_thread::sleep_for(connection_timeout - early_check + deadline_margin);
        pnr::RouteSearchBudget fresh_search("fresh search");
        pnr::RouteSearchBudget::enterSearch(&fresh_search);
    }
    catch (const pnr::RouteSearchTimeout &error)
    {
        const std::string_view message(error.what());
        failed = message.contains("connection timeout after " + std::to_string(connection_timeout.count()) + " seconds") &&
            message.contains("outer_deadline");
    }
    require(failed && router.route_stage_failed && router.active_route_request == nullptr,
            "a fresh nested search ran past its outer connection's deadline");
    require(std::ranges::any_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("ROUTE_CONNECTION_TIMEOUT_ROOT net=\"outer_deadline\"") &&
               event.contains("elapsed_ms=") && event.contains("process_cpu_ms=");
    }), "the timeout did not record the wall and CPU time of the outer connection");
    require(router.pending_route_todo.empty() && router.moving_deferred_todo.empty() &&
            router.moving_destination_todo.empty(), "a connection timeout scheduled another attempt");
    mesh.audit();
}

// Check periodic reporting, then watchdog recovery with three real routes and a fourth request.
// Called by case713() for an entirely successful diagnostic cycle and for one failed route.
void checkWatchdogDiagnosticRoutes(bool all_routes_available)
{
    using Clock = scalepnr::ElapsedClock;
    Mesh mesh;
    std::array<Task, 4> requests{
        connection(mesh, {1, 0}, {4, 0}), connection(mesh, {1, 2}, {4, 2}),
        connection(mesh, {1, 4}, {4, 4}), connection(mesh, {1, 6}, {4, 6})};
    mesh.line({{1, 0}, {4, 0}});
    if (all_routes_available)
        mesh.line({{1, 2}, {4, 2}});
    mesh.line({{1, 4}, {4, 4}});
    mesh.line({{1, 6}, {4, 6}});
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.resetRouteProgressWatchdog(3, "Moving Trunks", requests.size(), 1, 1);
    const auto now = Clock::now();
    const auto deadline = now + std::chrono::seconds(30);
    router.route_stage_deadline = deadline;
    router.route_stage_deadline_enabled = true;
    router.route_progress_watchdog.reset(
        requests.size(), now - std::chrono::seconds(2), std::chrono::seconds(1), 1, 1);
    require(!router.routeStageSearchCancelled() && router.watchdog_diagnostics.watchdog_detected,
            "the stalled stage did not start its diagnostic attempts");

    auto &watchdog = router.route_progress_watchdog;
    const auto sample = Clock::now() + std::chrono::seconds(2);
    require(!watchdog.takeDiagnosticSample(now) && watchdog.takeDiagnosticSample(sample) &&
                !watchdog.takeDiagnosticSample(sample) &&
                watchdog.takeDiagnosticSample(sample + std::chrono::seconds(1)) &&
                watchdog.observe(requests.size(), sample + std::chrono::seconds(1)).watchdog_expired &&
                router.watchdog_diagnostics.watchdog_attempts == 3,
            "reporting a stalled child must keep the watchdog armed and all three attempts available");

    for (size_t index = 0; index < 3; ++index)
    {
        const bool available = index != 1 || all_routes_available;
        require(router.routeNetTask(requests[index]) == available &&
                    router.routeTaskIsComplete(requests[index]) == available,
                "the diagnostic attempt did not produce the fixture's expected route");
    }

    require(router.route_stage_deadline == deadline, "watchdog recovery changed the stage deadline");
    require(router.routeStageSearchCancelled() != all_routes_available,
            "watchdog cancellation disagrees with the completed diagnostic routes");
    if (all_routes_available)
    {
        require(!router.watchdog_diagnostics.watchdog_detected &&
                    router.routeNetTask(requests.back()) && router.routeTaskIsComplete(requests.back()),
                "the recovered stage did not route the next connection");
    }

    mesh.audit();
}

} // namespace

// Keep Moving stage cancellation with the scheduler both before and after publishing placements.
// Called by runRoutingEngineRegression() for 7.13_moving_preserves_deadline_cancellation.
// Check root state lifetimes, first-pass recovery, stage cancellation and hard connection timeouts.
// Called by runRoutingEngineRegression() for 7.13_moving_preserves_deadline_cancellation.
void case713()
{
    {
        pnr::RouteSearchBudget parent("fastSearch", 2);
        require(pnr::RouteSearchBudget::enterSearch(&parent) && parent.consumeState(),
                "the forward root did not start with its state allowance");
        {
            const pnr::RouteSearchBudget::Pause pause(&parent);
            pnr::RouteSearchBudget child("localSearch", 2);
            require(pnr::RouteSearchBudget::enterSearch(&child) && child.consumeState() &&
                    child.consumeState() && !child.consumeState(), "the child did not own two states");
            require(pnr::RouteSearchBudget::enterSearch(&child) && !child.consumeState(),
                    "a STEP retry refilled an exhausted child search");
        }
        require(parent.consumeState() && !parent.consumeState(),
                "the child changed its parent's remaining states");
    }
    checkDeadlineAfterPublishedMove(HeldPassOutcome::stage_cancelled);
    checkDeadlineAfterPublishedMove(HeldPassOutcome::connection_expired);
    checkDeadlineAfterPublishedMove(HeldPassOutcome::no_route);
    checkDeadlineBeforePlacement();
    checkDeadlineOnNestedOutput();
    checkDeadlineDuringPlacement(ExpireOnMovingTrace::Trigger::placement_anchor);
    checkDeadlineDuringPlacement(ExpireOnMovingTrace::Trigger::fixed_retrace_end);
    checkFanoutDeadlineBeforeDispatch();
    checkConnectionDeadlineInNestedSearch();
    checkWatchdogDiagnosticRoutes(true);
    checkWatchdogDiagnosticRoutes(false);
}

} // namespace routing_engines
