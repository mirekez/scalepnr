#include "Mesh.h"

namespace routing_engines
{

static void checkCurrentPlacementBeforeRelocation()
{
    using namespace fpga;
    Mesh mesh(18, 10);
    constexpr Coord original{2, 4}, sink{14, 4}, new_driver{13, 6}, sibling_sink{2, 1};
    constexpr int blocked = 32, direct = 70, sibling_dst = 73, transit = 90, lanes = 6;
    auto &driver = mesh.cell(original, "fanout_driver", {{"O", true}}, true);
    auto &receiver = mesh.cell(sink, "held_receiver", {{"I0", false}}, true);
    auto &sibling = mesh.cell(sibling_sink, "existing_receiver", {{"I0", false}});
    receiver.outline.fixed = true;
    auto &signal = mesh.net(driver, "O", receiver, "I0", "driver_with_tree");
    mesh.net(driver, "O", sibling, "I0", "driver_with_tree");
    auto request = mesh.task(signal, driver, receiver);
    auto incumbent = mesh.task(signal, driver, sibling);
    mesh.packable(new_driver);

    for (int x = 8; x < 13; ++x)
        for (int from = 0; from < lanes; ++from)
            for (int to = 0; to < lanes; ++to)
                mesh.jump({x, 4}, {x + 1, 4}, transit + from, transit + to, to);
    for (int from = 0; from < lanes; ++from)
        mesh.jump({13, 4}, sink, transit + from, blocked);
    mesh.arc(sink, CB_NODE_DST, blocked, CB_NODE_LOCAL, input_local);

    const auto old_branch = mesh.line({original, sibling_sink}, output_local, input_local, 7);
    Route requested{mesh.pin(new_driver, output_local, true),
                    mesh.jump(new_driver, sink, output_local, direct, 8, true)};
    mesh.ground(requested, sink, direct);
    Route reconnected{mesh.pin(new_driver, output_local, true),
                      mesh.jump(new_driver, {7, 4}, output_local, sibling_dst, 9, true),
                      mesh.jump({7, 4}, sibling_sink, sibling_dst, sibling_dst, 9)};
    mesh.ground(reconnected, sibling_sink, sibling_dst);
    mesh.finalize();
    mesh.store(incumbent, old_branch);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    const auto before = work(Engine::moving_trunk);
    pnr::RouteDesign::MovingConnectionFailure parent;
    std::string reason;
    const bool connected = router.routeWithDriverMoving(request, nullptr, &reason, nullptr,
                                                        nullptr, nullptr, &parent);
    require(connected && driver.coord == new_driver, "Moving did not reach the short relocation: " + reason);
    const auto expanded = work(Engine::moving_trunk) - before;
    require(expanded < 18000, "the held preview delayed relocation by " + std::to_string(expanded) + " states");
    expectPath(mesh.route(request), requested);
    expectPath(mesh.route(incumbent), reconnected);
    require(router.pending_route_todo.empty(), "Moving left a prior Fanout unfinished");
    mesh.audit();
}
// Limit the initial proof at a movable driver with a completed Fanout before finding a new Takeoff.
// Called by case822() to exercise relocation while preserving the driver's completed output.

static void checkUnchangedDriverKeepsScheduledInput(bool moving_trunks)
{
    Mesh mesh;
    const Coord source{2, 4}, new_sink{8, 4}, input_source{1, 2};
    auto &driver = mesh.cell(source, "placed_driver", {{"I0", false}, {"O", true}}, true);
    auto &receiver = mesh.cell(new_sink, "new_sink", {{"I0", false}});
    auto &upstream = mesh.cell(input_source, "upstream_driver", {{"O", true}});
    auto &output = mesh.net(driver, "O", receiver, "I0", "placed_output");
    auto &input = mesh.net(upstream, "O", driver, "I0", "scheduled_input");
    auto request = mesh.task(output, driver, receiver);
    const auto pending = mesh.task(input, upstream, driver);

    const auto expected = mesh.line({source, {5, 4}, new_sink}, output_local, input_local, 8);
    mesh.finalize();
    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = moving_trunks ? pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX
                                               : pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    auto &scheduled = moving_trunks ? router.fanout_route_todo : router.route_todo;
    scheduled.push_back(pending);
    require(router.movingInputTasks(driver).size() == 1,
            "the separately scheduled input is missing from the driver's live inputs");

    std::string reason;
    bool moved = false;
    pnr::RouteDesign::MovingConnectionFailure parent;
    const bool connected = router.routeWithDriverMoving(request, nullptr, &reason,
        nullptr, &moved, nullptr, &parent);
    require(connected && !moved && driver.coord == source,
            "the placed output took over an unrelated queued input: " + reason);
    expectPath(mesh.route(request), expected);
    require(scheduled.size() == 1 && pnr::route_detail::sameRouteTask(scheduled.front(), pending) &&
                router.route_todo.size() + router.fanout_route_todo.size() == 1 &&
                !router.routeTaskIsComplete(pending) && router.pending_route_todo.empty(),
            "the placed output changed the scheduled input or created deferred work");
    mesh.audit();
}
// Finish a new output at the current placement despite a separately scheduled, blocked input.
// Called by case822() for the unchanged-driver path in both Moving stages.

void case822()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, alternative{5, 4}, requested_sink{8, 4}, existing_sink{2, 6};
    auto &driver = mesh.cell(source, "driver", {{"O", true}}, true);
    auto &request = mesh.cell(requested_sink, "requested_sink", {{"I0", false}});
    auto &existing = mesh.cell(existing_sink, "existing_sink", {{"I0", false}});
    auto &requested_signal = mesh.net(driver, "O", request, "I0", "requested_branch");
    auto &existing_signal = mesh.net(driver, "O", existing, "I0", "existing_branch");
    auto task = mesh.task(requested_signal, driver, request);
    auto existing_task = mesh.task(existing_signal, driver, existing);
    mesh.packable(alternative);

    const auto requested_route = mesh.line({source, alternative, requested_sink});
    const auto existing_route = mesh.line({source, existing_sink});
    mesh.arc(alternative, CB_NODE_LOCAL, output_local, CB_NODE_SRC, requested_route[2].jump);
    mesh.line({alternative, existing_sink});
    mesh.store(existing_task, existing_route);
    mesh.finalize();

    mesh.router.moving_stage = true;
    std::string reason;
    bool moved = false;
    const bool complete = mesh.router.routeWithDriverMoving(task, nullptr, &reason, nullptr, &moved);
    require(complete, reason);
    require(!moved && driver.coord == source,
            "Moving relocated a driver before checking the current Takeoff for its new branch");
    expectPath(mesh.route(task), requested_route);
    expectPath(mesh.route(existing_task), existing_route);
    mesh.audit();
    checkCurrentPlacementBeforeRelocation();
    checkUnchangedDriverKeepsScheduledInput(false);
    checkUnchangedDriverKeepsScheduledInput(true);
}
// Route from the current placement before searching for a new place for a driver with a completed tree.
// Called by runRoutingEngineRegression() for 8.22_moving_tries_placed_source_with_completed_tree.

} // namespace routing_engines
