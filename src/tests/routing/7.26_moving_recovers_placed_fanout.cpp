#include "Mesh.h"

namespace routing_engines
{

void case726()
{
    Mesh mesh;
    const Coord source{1, 4}, landing{3, 4}, relay{6, 4}, sink{8, 4}, completed_sink{1, 6};
    auto &driver = mesh.cell(source, "fixed_driver", {{"O", true}});
    auto &stable = mesh.cell(completed_sink, "stable_sink", {{"I0", false}});
    auto &target = mesh.cell(sink, "pending_sink", {{"I0", false}});
    driver.outline.fixed = true;

    auto &net = mesh.net(driver, "O", stable, "I0", "recovered_fanout");
    mesh.net(driver, "O", target, "I0", "recovered_fanout");
    const auto seed = mesh.task(net, driver, stable);
    auto task = mesh.task(net, driver, target);
    task.fanout = true;

    const auto retained = mesh.line({source, completed_sink}, output_local, input_local, 1);
    const auto expected = mesh.line({source, landing, relay, sink});
    mesh.store(seed, retained);
    const auto victim = occupyJump(mesh, expected[1]);
    mesh.finalize();

    mesh.router.moving_stage = true;
    mesh.router.route_preemption_enabled = true;
    require(!mesh.router.movingSourceNeedsRelocation(task), "fixture needs a completed Fanout seed");
    require(mesh.router.routeTaskOrFail(task, "Moving destinations", 80, true, true),
            "Moving lost the occupied Takeoff after exhausting destination placements");
    require(driver.coord == source && target.coord == sink, "recovery moved an endpoint");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(seed), retained);
    expectPath(mesh.route(victim.task), victim.bypass);
    mesh.audit();
}
// Recover a placed Fanout through an occupied Takeoff after the sink move exhausts.
// Called by runRoutingEngineRegression() for 7.26_moving_recovers_placed_fanout.

} // namespace routing_engines
