#include "Mesh.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"
#include "on_return.h"

#include <utility>

namespace routing_engines
{
// Preserve a completed input for both explicit and enclosing route holds during sink relocation.
// Called by runRoutingEngineRegression() for 8.120_moving_preserves_completed_output_to_held_sink.
void case8120()
{
    Mesh mesh(12, 10);
    constexpr Coord source{2, 4}, alternate_source{6, 4}, sink{8, 4}, alternate_sink{4, 4}, held{8, 6};
    auto &driver = mesh.cell(source, "driver", {{"O", true}}, true);
    auto &middle = mesh.cell(sink, "middle", {{"I0", false}, {"O", true}}, true);
    auto &receiver = mesh.cell(held, "held", {{"I0", false}, {"I1", false}}, true);
    constexpr Coord other_site{10, 6};
    auto &other = mesh.cell(other_site, "other", {{"O", true}}, true);
    auto &outer_net = mesh.net(other, "O", receiver, "I1", "outer");
    auto outer = mesh.task(outer_net, other, receiver, "I1");
    constexpr int outer_dst = anchor_node + 1;
    Route outer_path{mesh.pin(other_site, output_local, true),
                     mesh.jump(other_site, held, output_local, outer_dst, 1, true)};
    mesh.ground(outer_path, held, outer_dst, secondary_local);
    mesh.packable(alternate_source);
    mesh.packable(alternate_sink);
    auto &trigger_net = mesh.net(driver, "O", middle, "I0", "trigger");
    auto &held_net = mesh.net(middle, "O", receiver, "I0", "completed_input");
    auto trigger = mesh.task(trigger_net, driver, middle);
    auto completed = mesh.task(held_net, middle, receiver);

    const auto incumbent = mesh.line({sink, held});
    const auto expected = mesh.line({alternate_source, sink});
    mesh.line({source, alternate_sink});
    mesh.line({alternate_sink, {4, 6}});
    mesh.finalize();
    mesh.store(completed, incumbent);
    mesh.store(outer, outer_path);
    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    startMovingStageTimers(router);
    router.moving_input_cells.insert(&receiver);
    std::string reason;
    pnr::RouteDesign::MovingConnectionFailure failure;
    require(!router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason, false, nullptr, &failure),
            "Moving accepted a sink position unable to reach the held input");
    require(!failure.published_move && middle.coord == sink && router.routeTaskIsComplete(completed),
            "Moving disconnected a completed input to an enclosing placement");
    expectPath(mesh.route(completed), incumbent);

    router.moving_input_cells.erase(&receiver);
    pnr::RouteDesign::ActiveRouteRequest parent(router, outer, true);
    using pnr::route_detail::RouteTaskObserver;
    bool displaced_input = false;
    // Detect an unnecessary reconnection even if rollback restores the original path.
    // Called by TaskCongestionDiagnostic at recursive routing call boundaries.
    const auto observe = [&](const Task &task, std::string_view, bool entering)
    {
        if (entering && task.net == &held_net)
            displaced_input = true;
    };
    const RouteTaskObserver::Callback callback(observe);
    const auto previous = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = previous; });
    reason.clear();
    require(!router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason, false, nullptr, &failure),
            "Moving accepted a sink position unable to reach the enclosing receiver");
    require(!displaced_input && !failure.published_move && middle.coord == sink,
            "Moving displaced a second completed input of the enclosing receiver");
    expectPath(mesh.route(completed), incumbent);
    expectPath(mesh.route(outer), outer_path);

    require(router.routeWithDriverMoving(trigger, nullptr, &reason), reason);
    require(driver.coord == alternate_source && middle.coord == sink && receiver.coord == held,
            "Moving did not use the alternate driver position");
    require(router.routeTaskIsComplete(trigger) && router.routeTaskIsComplete(completed) &&
                !router.routeStageSearchCancelled(), "Moving left an incomplete connection");
    expectPath(mesh.route(trigger), expected);
    expectPath(mesh.route(completed), incumbent);
    require(!displaced_input, "Driver relocation disturbed the completed receiver input");
    require(parent.finish(true), "The enclosing request lost its route");
    expectPath(mesh.route(outer), outer_path);
    mesh.audit();
}
} // namespace routing_engines
