#include "Mesh.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"
#include "on_return.h"

#include <utility>

namespace routing_engines
{
static void checkDriverPlacementPasses(bool placed_input, bool expire_first_search = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord old_child{0, 2}, new_child{5, 2}, original{9, 4};
    constexpr Coord first{6, 3}, second{4, 3}, sink_tile{8, 3};
    auto &child = mesh.cell(old_child, "upstream", {{"O", true}}, true);
    auto &driver = mesh.cell(original, "driver", {{"I0", false}, {"O", true}}, true);
    auto &sink = mesh.cell(sink_tile, "sink", {{"I0", false}}, true);
    sink.outline.fixed = true;
    mesh.packable(first);
    mesh.packable(second);
    mesh.packable(new_child);

    auto &trunk_net = mesh.net(driver, "O", sink, "I0", "trunk");
    auto &input_net = mesh.net(child, "O", driver, "I0", "input");
    auto trunk = mesh.task(trunk_net, driver, sink);
    auto input = mesh.task(input_net, child, driver);
    const auto exit = mesh.jump(first, sink_tile, output_local, anchor_node, 0, true);
    mesh.arc(sink_tile, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, input_local);
    mesh.jump(second, first, output_local, anchor_node + 1, 0, true);
    mesh.arc(first, CB_NODE_DST, anchor_node + 1, CB_NODE_SRC, exit.jump);
    mesh.line({new_child, first}, output_local, input_local, 1);
    if (placed_input)
        mesh.line({old_child, second}, output_local, input_local, 1);
    else
        mesh.line({{2, 2}, second}, output_local, input_local, 1);
    mesh.finalize();

    std::vector<Coord> fixed_probes, child_moves;
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        if (!entering || task.net != &input_net)
            return;
        if (operation == "routeNetTask")
        {
            fixed_probes.push_back(driver.coord);
            if (expire_first_search && fixed_probes.size() == 1)
            {
                pnr::RouteSearchBudget budget("held_driver_input");
                pnr::RouteSearchBudget::enterSearch(&budget);
                pnr::RouteSearchBudget::expiredAt(scalepnr::ElapsedClock::now() + std::chrono::seconds(1), &budget);
            }
        }
        if (operation == "routeWithDriverMoving")
            child_moves.push_back(driver.coord);
    };
    // Optionally expire the first input search after the new driver and its trunk are installed.
    // Called by TaskCongestionDiagnostic on entry to the corresponding route operation.
    const RouteTaskObserver::Callback callback(observe);
    const auto previous = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = previous; });

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    startMovingStageTimers(router);
    std::string reason;
    const bool complete = router.routeWithDriverMoving(trunk, nullptr, &reason);
    require(complete && !router.routeStageSearchCancelled(), reason);
    if (expire_first_search)
    {
        require(fixed_probes.size() >= 2 && fixed_probes[0] == first && fixed_probes[1] == first,
                "an expired held pass must restart at the first driver site");
        require(std::ranges::count_if(router.failure_decisions, [](const auto &event)
        {
            return event.contains("MOVING_FIRST_ATTEMPT_TIMEOUT") && event.contains("timer=held_driver_input");
        }) == 1 && !router.route_stage_failed, "the driver search timeout must cause one restart");
    }
    else
        require(!fixed_probes.empty() && fixed_probes.front() == first &&
                    std::ranges::find(fixed_probes, second) != fixed_probes.end(),
                "the held input must be attempted at both parent sites");
    if (placed_input)
        require(driver.coord == second && child.coord == old_child && child_moves.empty(),
                "a later position can route from the existing upstream driver");
    else
        require(driver.coord == first && child.coord == new_child && child_moves == std::vector{first},
                "the second trace must revisit the first site to move its upstream driver");
    require(router.routeTaskIsComplete(trunk) && router.routeTaskIsComplete(input),
            "both the trunk and its input must be complete");
    mesh.audit();
}
// Check driver placement with a reachable input, a displaced input and an expired held search.
// Called by case8159() with and without a fixed route to the later site.
// Each position exposes its own Landing and is observed before any upstream placement changes.

void case8159()
{
    checkDriverPlacementPasses(true);
    checkDriverPlacementPasses(false);
    checkDriverPlacementPasses(false, true);
}
// Check driver placement pass order and recovery after the first search timeout.
// Called by runRoutingEngineRegression() for 8.159_moving_driver_restarts_placement_search.
} // namespace routing_engines
