#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

static void checkRejectedReplacement(bool same_placement)
{
    using namespace fpga;
    Mesh mesh;
    const Coord old{1, 4}, first{3, 4}, sink{8, 4};
    const Coord second = same_placement ? first : Coord{3, 6};
    const Coord first_landing{5, 4}, second_landing{5, 6};
    auto &driver = mesh.cell(old, "driver", {{"O", true}}, true);
    auto &load = mesh.cell(sink, "receiver", {{"I0", false}});
    load.outline.fixed = true;
    mesh.packable(first);
    if (!same_placement)
        mesh.packable(second);
    auto &net = mesh.net(driver, "O", load, "I0", "needs_takeoff");
    auto task = mesh.task(net, driver, load);
    const auto rejected = mesh.line({first, first_landing, sink});
    const auto expected = mesh.line({second, second_landing, sink}, output_local, input_local, 1);

    auto &first_driver = mesh.cell({1, 2}, "first_transit_driver", {{"O", true}});
    auto &first_sink = mesh.cell({7, 2}, "first_transit_sink", {{"I0", false}});
    auto &first_net = mesh.net(first_driver, "O", first_sink, "I0", "immovable_transit");
    const auto first_task = mesh.task(first_net, first_driver, first_sink);
    Route first_path{mesh.pin(first_driver.coord, output_local, true),
                     mesh.jump(first_driver.coord, first, output_local, 70, 7, true),
                     mesh.jump(first, first_landing, 70, rejected[1].dst, 0),
                     mesh.jump(first_landing, first_sink.coord, rejected[1].dst, 71, 7)};
    mesh.ground(first_path, first_sink.coord, 71);

    auto &second_driver = mesh.cell({1, 8}, "second_transit_driver", {{"O", true}});
    auto &second_sink = mesh.cell({7, 8}, "second_transit_sink", {{"I0", false}});
    auto &second_net = mesh.net(second_driver, "O", second_sink, "I0", "replaceable_transit");
    const auto second_task = mesh.task(second_net, second_driver, second_sink);
    Route second_path{mesh.pin(second_driver.coord, output_local, true),
                      mesh.jump(second_driver.coord, second, output_local, 72, 7, true),
                      mesh.jump(second, second_landing, 72, expected[1].dst, 1),
                      mesh.jump(second_landing, second_sink.coord, expected[1].dst, 73, 7)};
    mesh.ground(second_path, second_sink.coord, 73);
    Route replacement{second_path[0], second_path[1],
                      mesh.jump(second, second_sink.coord, 72, 73, 8)};
    replacement.insert(replacement.end(), second_path.end() - 2, second_path.end());
    mesh.finalize();
    mesh.store(first_task, first_path);
    mesh.store(second_task, second_path);

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    std::string reason;
    pnr::RouteDesign::MovingConnectionFailure parent;
    const bool complete = same_placement
        ? router.routeWithDriverMoving(task, nullptr, &reason, nullptr, nullptr, nullptr, &parent)
        : router.moveUnfinishedTrunk(task, nullptr, &reason);
    require(complete, reason);
    require(driver.coord == second && load.coord == sink && router.routeTaskIsComplete(task),
            "Moving Trunks did not continue to the available driver placement");
    if (same_placement)
        require(driver.pos == 3, "a replacement refusal displaced a driver that had another path in the same slot");
    require(std::ranges::any_of(router.failure_decisions, [](const std::string &decision)
            { return decision.contains("TRUNK_LEASE_REJECT phase=replacement_proof") &&
                     decision.contains("resource=(3,4)/3"); }),
            "the fixture did not reject the first placement's replacement proof");
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(first_task), first_path);
    expectPath(mesh.route(second_task), replacement);
    require(router.pending_route_todo.empty(), "a rejected preemption queued an owner");
    mesh.audit();
}
// Continue Moving Trunks past a rejected victim replacement and verify every resulting lease.
// Called by case818() with the next Takeoff available at the same or a different placement.

void case818()
{
    checkRejectedReplacement(false);
    checkRejectedReplacement(true);
}
// Verify placement retries and route retries after an occupied Takeoff is refused.
// Called by runRoutingEngineRegression() for 8.18_moving_trunks_retry_rejected_preemption.

} // namespace routing_engines
