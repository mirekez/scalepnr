#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
namespace
{

void checkRemoteTrunkBeforeDriverMove(bool recursive_input)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(30, 10);
    constexpr Coord old_driver{4, 4}, first_landing{5, 4};
    constexpr Coord corridor_end{18, 4}, new_driver{24, 4}, sink{24, 5};
    constexpr int first_lane = 80, track_a = 90, track_b = 91;
    auto &driver = mesh.cell(old_driver, "moving_driver", {{"O", true}}, true);
    auto &load = mesh.cell(sink, "held_load", {{"I0", false}, {"I1", false}});
    load.outline.fixed = true;
    mesh.packable(new_driver);
    auto &net = mesh.net(driver, "O", load, "I0", "remote_trunk");
    auto task = mesh.task(net, driver, load);
    const auto expected = mesh.line({new_driver, sink});

    Route prefix{mesh.pin(old_driver, output_local, true)};
    for (int lane = 0; lane < 9; ++lane)
    {
        const int arrival = first_lane + lane;
        const auto jump = mesh.jump(old_driver, first_landing, output_local, arrival, lane, true);
        if (lane == 0)
            prefix.push_back(jump);
        mesh.jump(first_landing, {6, 4}, arrival, track_a);
        mesh.jump(first_landing, {6, 4}, arrival, track_b, 1);
    }

    for (int x = 6; x < corridor_end.x; ++x)
        for (int arrival : {track_a, track_b})
        {
            mesh.jump({x, 4}, {x + 1, 4}, arrival, track_a);
            mesh.jump({x, 4}, {x + 1, 4}, arrival, track_b, 1);
        }

    mesh.arc(corridor_end, CB_NODE_DST, track_a, CB_NODE_LOCAL, 181);
    mesh.arc(corridor_end, CB_NODE_DST, track_b, CB_NODE_LOCAL, 182);

    auto &router = mesh.router;
    router.moving_stage = true;
    std::string reason;
    if (recursive_input)
    {
        constexpr Coord trigger_driver{23, 5};
        constexpr int trigger_landing = 70;
        auto &trigger = mesh.cell(trigger_driver, "trigger_driver", {{"O", true}});
        auto &trigger_net = mesh.net(trigger, "O", load, "I1", "trigger");
        const auto parent = mesh.task(trigger_net, trigger, load, "I1");
        Route parent_path{mesh.pin(trigger_driver, output_local, true),
                          mesh.jump(trigger_driver, sink, output_local, trigger_landing, 0, true)};
        mesh.ground(parent_path, sink, trigger_landing, secondary_local);
        mesh.finalize();
        mesh.store(task, std::move(prefix));
        mesh.store(parent, parent_path);
        router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
        pnr::RouteDesign::ActiveRouteRequest moving_request{router, parent, true};

        const auto before = work(Engine::moving_destination);
        std::vector<Task> inputs{task};
        const bool complete = router.moveInputSources(inputs, &reason);
        require(complete, reason);
        const auto expanded = work(Engine::moving_destination) - before;
        require(expanded > fixed_trace_budget && expanded <= initial_moving_placement_states + 40,
                "the recursive input spent " + std::to_string(expanded) +
                    " forward states before driver relocation");
        expectPath(mesh.route(parent), parent_path);
    }

    else
    {
        mesh.finalize();
        router.moving_trunks_stage = true;
        router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
        const auto before = work(Engine::moving_destination);
        require(!tracePlacedMovingFixture(router, task),
                "the original driver unexpectedly reached the sink");
        const auto expanded = work(Engine::moving_destination) - before;
        require(expanded > fixed_trace_budget && expanded <= initial_moving_placement_states + 40,
                "the placed trunk spent " + std::to_string(expanded) +
                    " forward states before driver relocation");

        const bool complete = router.routeWithDriverMoving(task, nullptr, &reason);
        require(complete, reason);
    }

    require(driver.coord == new_driver && load.coord == sink && router.routeTaskIsComplete(task),
            "Moving Trunks did not connect the input from the available driver position");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Verify bounded placed probes and exact Backward relocation for a direct Trunk and a nested input.
// Called by case832() for the Moving Trunks and Moving destinations entry points.

} // namespace

void case832()
{
    checkRemoteTrunkBeforeDriverMove(false);
    checkRemoteTrunkBeforeDriverMove(true);
}
// Exercise remote driver relocation both directly and from an enclosing sink move.
// Called by runRoutingEngineRegression() for 8.32_moving_remote_trunk_leaves_work_for_driver_move.

} // namespace routing_engines
