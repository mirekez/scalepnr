#include "Mesh.h"
#include "MovingLimits.h"
#include "RouteTaskTiming.h"
#include "RouteTaskObserver.h"
#include "on_return.h"

#include <utility>

namespace routing_engines
{
namespace
{

enum class RecoveryEntry
{
    displaced_trunk,
    moved_input,
    scheduler,
    active_task,
    fixed_endpoints,
    held_output,
    active_feedback_sink
};

Transit installVictim(Mesh &mesh, const char *name, const Wire &contested,
                      Coord source, Coord bypass, Coord sink)
{
    auto &driver = mesh.cell(source, std::string(name) + "_driver", {{"O", true}});
    auto &load = mesh.cell(sink, std::string(name) + "_sink", {{"I0", false}});
    auto &net = mesh.net(driver, "O", load, "I0", name);
    const auto task = mesh.task(net, driver, load);
    constexpr int prefix_landing = 70, bypass_landing = 71, terminal_landing = 72;
    Route original{mesh.pin(source, output_local, true),
                   mesh.jump(source, contested.from, output_local, prefix_landing, 7, true),
                   mesh.jump(contested.from, contested.to, prefix_landing, contested.dst,
                             contested.jump & 15),
                   mesh.jump(contested.to, bypass, contested.dst, bypass_landing, 7),
                   mesh.jump(bypass, sink, bypass_landing, terminal_landing, 7)};
    mesh.ground(original, sink, terminal_landing);
    Route replacement{original[0], original[1],
                      mesh.jump(contested.from, bypass, prefix_landing, bypass_landing, 8),
                      original[4], original[5], original[6]};
    mesh.finalize();
    const size_t binding = mesh.store(task, original);
    return {task, std::move(original), std::move(replacement), binding};
}
// Lease a contested physical jump as transit and leave its owner an exact Repair bypass.
// Called for the Fanout's Takeoff and Grounding victims by checkPlacedEndpoints().

void checkPlacedEndpoints(bool protected_grounding, RecoveryEntry entry)
{
    Mesh mesh;
    const Coord source{1, 4}, first{3, 4}, last{6, 4}, sink{8, 4}, peer{1, 6};
    Task task, feedback;
    Route feedback_path;
    if (entry == RecoveryEntry::held_output)
    {
        auto &driver = mesh.cell(source, "driver", {{"O", true}, {"I0", false}});
        auto &load = mesh.cell(sink, "held", {{"I0", false}, {"O", true}});
        auto &signal = mesh.net(driver, "O", load, "I0", "request");
        task = mesh.task(signal, driver, load);
        auto &enclosing = mesh.net(load, "O", driver, "I0", "enclosing_feedback");
        feedback = mesh.task(enclosing, load, driver);
        feedback_path = mesh.line({sink, source}, output_local, input_local, 3);
    }
    else if (entry == RecoveryEntry::moved_input)
    {
        auto &driver = mesh.cell(source, "driver", {{"O", true}}, true);
        auto &load = mesh.cell(sink, "load", {{"I0", false}}, true);
        auto &signal = mesh.net(driver, "O", load, "I0", "request");
        task = mesh.task(signal, driver, load);
        const Coord spare{5, 5};
        mesh.packable(spare);
        Route alternate{mesh.jump(spare, sink, output_local, 96, 1, true)};
        mesh.ground(alternate, sink, 96, input_local);
    }
    else
        task = connection(mesh, source, sink);
    const auto expected = mesh.line({source, first, last, sink});
    const auto takeoff = installVictim(mesh, "takeoff", expected[1], {0, 2}, {5, 2}, {8, 2});
    const auto grounding = installVictim(mesh, "grounding", expected[3], {3, 7}, {7, 7}, {8, 8});
    grounding.task.net->route_protected = protected_grounding;

    auto &sibling = mesh.cell(peer, "sibling", {{"I0", false}});
    mesh.net(*task.from, "O", sibling, "I0", "request");
    const auto trunk = mesh.task(*task.net, *task.from, sibling);
    const auto trunk_path = mesh.line({source, peer});
    mesh.finalize();
    const bool moved_input = entry == RecoveryEntry::moved_input;
    const bool displaced_trunk = moved_input || entry == RecoveryEntry::displaced_trunk;
    if (!displaced_trunk)
        mesh.store(trunk, trunk_path);
    if (!feedback_path.empty())
        mesh.store(feedback, feedback_path);
    task.fanout = !displaced_trunk;
    task.attempt = 1;

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    if (displaced_trunk)
    {
        startMovingStageTimers(router);
        router.moving_trunks_stage = !moved_input;
        router.route_progress_stage = moved_input ? pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX
                                                   : pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
        router.moving_input_cells.insert(moved_input ? task.to : task.from);
        std::vector connections{task};
        pnr::RouteDesign::MovingConnectionFailure failure;
        std::string reason;
        bool started_relocation = false;
        bool checked_driver = false;
        const auto observe = [&](const Task &active, std::string_view operation, bool entering)
        {
            if (entering && active.to == task.to)
            {
                started_relocation |= operation == "routeWithDriverMoving";
                checked_driver |= operation == "driverMoving";
            }
        };
        // Check that the input finishes without opening driver relocation.
        // Called by the route task observer on entry and exit of each operation.
        using pnr::route_detail::RouteTaskObserver;
        const RouteTaskObserver::Callback callback(observe);
        const auto old = std::exchange(RouteTaskObserver::current, &callback);
        const on_return restore([&] { RouteTaskObserver::current = old; });
        const bool complete = moved_input ? router.moveInputSources(connections, &reason, failure, true)
                                          : router.rerouteMovedOutputs(connections, &reason, failure);
        require(complete && !router.routeStageSearchCancelled(),
                "failed to reconnect the displaced trunk at its existing sink: " + reason);
        if (moved_input)
            require(checked_driver && !started_relocation,
                    "the backward input check must complete before driver relocation starts");
    }
    else if (entry == RecoveryEntry::held_output || entry == RecoveryEntry::active_feedback_sink)
    {
        const bool active_sink = entry == RecoveryEntry::active_feedback_sink;
        if (active_sink)
            router.moving_input_cells.insert(task.to);
        pnr::RouteDesign::ActiveRouteRequest enclosing_move(router, active_sink ? trunk : feedback, true);
        std::vector outputs{task};
        pnr::RouteDesign::MovingConnectionFailure failure;
        std::string reason;
        const bool complete = router.rerouteMovedOutputs(outputs, &reason, failure);
        require(complete == !protected_grounding,
                reason.empty() ? "held output crossed protected Grounding" : reason);
        require(!router.route_stage_failed && enclosing_move.finish(complete) == complete,
                "the held output changed the enclosing Repair result");
        if (active_sink)
            require(router.moving_input_cells.erase(task.to) == 1,
                    "fixed-endpoint recovery removed the enclosing move's active sink");
        else
            expectPath(mesh.route(feedback), feedback_path);
    }
    else if (entry == RecoveryEntry::fixed_endpoints)
    {
        require(!router.routeWithDriverMoving(task, nullptr, nullptr, nullptr, nullptr,
                                              nullptr, nullptr, /*fixed_endpoints=*/true),
                "the backward proof accepted a protected Grounding");
    }
    else if (entry == RecoveryEntry::active_task)
    {
        router.moving_focus_inst = task.to;
        require(router.routeTaskOrFail(task, "Moving destinations", 5, true, true, false),
                "the active Fanout exhausted before the backward proof");
        require(router.moving_focus_inst == task.to, "placed recovery changed the active focus");
        router.moving_focus_inst = nullptr;
    }
    else
    {
        router.route_todo.push_back(task);
        std::array<pnr::route_detail::RouteStageReport, 6> reports{};
        router.routeMovingConnections(reports);
    }

    require(task.from->coord == source && task.to->coord == sink && !router.moving_focus_inst,
            "placed recovery changed an endpoint or opened a placement focus");
    if (!displaced_trunk)
        expectPath(mesh.route(trunk), trunk_path);
    if (protected_grounding)
    {
        require(!router.routeTaskIsComplete(task) && router.route_stats.preempt_success == 0,
                "placed recovery cut transit before proving the protected Grounding");
        expectPath(mesh.route(takeoff.task), takeoff.original);
        expectPath(mesh.route(grounding.task), grounding.original);
    }
    else
    {
        require(router.routeTaskIsComplete(task) && router.route_todo.empty(),
                "Moving destinations failed before recovering the placed Fanout backward");
        require(router.route_stats.preempt_success == 2 && router.pending_route_todo.empty(),
                "placed recovery did not finish both transit victims");
        expectPath(mesh.route(task), expected);
        expectPath(mesh.route(takeoff.task), takeoff.bypass);
        expectPath(mesh.route(grounding.task), grounding.bypass);
    }
    mesh.audit();
}
// Verify both endpoint replacements and preserve placements for moved inputs and outputs.
// Called by case735() for trunk and Fanout reconnection, active dispatch and held endpoints.

} // namespace

void case735()
{
    checkPlacedEndpoints(false, RecoveryEntry::displaced_trunk);
    checkPlacedEndpoints(false, RecoveryEntry::moved_input);
    checkPlacedEndpoints(false, RecoveryEntry::scheduler);
    checkPlacedEndpoints(false, RecoveryEntry::active_task);
    checkPlacedEndpoints(true, RecoveryEntry::fixed_endpoints);
    checkPlacedEndpoints(false, RecoveryEntry::held_output);
    checkPlacedEndpoints(true, RecoveryEntry::held_output);
    checkPlacedEndpoints(false, RecoveryEntry::active_feedback_sink);
}
// Check both directions of trunk reconnection and the Fanout controls.
// Called by runRoutingEngineRegression() for 7.35_moving_rechecks_occupied_endpoints_backward.

} // namespace routing_engines
