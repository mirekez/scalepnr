#include "Mesh.h"
#include "RouteTaskTiming.h"

namespace routing_engines
{
namespace
{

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

void checkPlacedEndpoints(bool protected_grounding, bool dispatch_active_task)
{
    Mesh mesh;
    const Coord source{1, 4}, first{3, 4}, last{6, 4}, sink{8, 4}, peer{1, 6};
    auto task = connection(mesh, source, sink);
    const auto expected = mesh.line({source, first, last, sink});
    const auto takeoff = installVictim(mesh, "takeoff", expected[1], {0, 2}, {5, 2}, {8, 2});
    const auto grounding = installVictim(mesh, "grounding", expected[3], {3, 7}, {7, 7}, {8, 8});
    grounding.task.net->route_protected = protected_grounding;

    auto &sibling = mesh.cell(peer, "sibling", {{"I0", false}});
    mesh.net(*task.from, "O", sibling, "I0", "request");
    const auto trunk = mesh.task(*task.net, *task.from, sibling);
    const auto trunk_path = mesh.line({source, peer});
    mesh.finalize();
    mesh.store(trunk, trunk_path);
    task.fanout = true;
    task.attempt = 1;

    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    if (protected_grounding)
    {
        require(!router.routeWithDriverMoving(task, nullptr, nullptr, nullptr, nullptr,
                                              nullptr, nullptr, /*fixed_endpoints=*/true),
                "the backward proof accepted a protected Grounding");
    }
    else if (dispatch_active_task)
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
        pnr::MovingStageState<Task> moving;
        int low_progress = 0;
        std::array<pnr::route_detail::RouteStageReport, 6> reports{};
        router.performMovingRelocation(moving, low_progress, reports, [](const char *) {});
    }

    require(task.from->coord == source && task.to->coord == sink && !router.moving_focus_inst,
            "placed recovery changed an endpoint or opened a placement focus");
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
        require(router.route_stats.preempt_success == 2 && router.pending_route_todo.empty() &&
                    router.repair_restart_todo.empty(),
                "placed recovery did not finish both transit victims");
        expectPath(mesh.route(task), expected);
        expectPath(mesh.route(takeoff.task), takeoff.bypass);
        expectPath(mesh.route(grounding.task), grounding.bypass);
    }
    mesh.audit();
}
// Check a placed Fanout with two occupied endpoint jumps and a protected-victim variant.
// Called by case735() for scheduler selection, active dispatch, and protected Grounding.

} // namespace

void case735()
{
    checkPlacedEndpoints(false, false);
    checkPlacedEndpoints(false, true);
    checkPlacedEndpoints(true, false);
}
// Recover a placed Fanout by letting Moving Trunks prove both endpoint cuts together.
// Called by runRoutingEngineRegression() for 7.35_moving_rechecks_occupied_endpoints_backward.

} // namespace routing_engines
