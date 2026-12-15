#include "Mesh.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"
#include "on_return.h"

#include <utility>

namespace routing_engines
{
static void checkDriverPlacementPasses(bool placed_input)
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
    const auto exit = mesh.jump(first, sink_tile, output_local, landing_node, 0, true);
    mesh.arc(sink_tile, CB_NODE_DST, landing_node, CB_NODE_LOCAL, input_local);
    mesh.jump(second, first, output_local, landing_node + 1, 0, true);
    mesh.arc(first, CB_NODE_DST, landing_node + 1, CB_NODE_SRC, exit.jump);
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
            fixed_probes.push_back(driver.coord);
        if (operation == "routeWithDriverMoving")
            child_moves.push_back(driver.coord);
    };
    // Observe placed input attempts and use of the recursive driver entry.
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
// Check both outcomes of the driver placement trace with an incident input.
// Called by case8159() with and without a fixed route to the later site.
// Each position exposes its own Grounding and is observed before any upstream placement changes.

void case8159()
{
    checkDriverPlacementPasses(true);
    checkDriverPlacementPasses(false);
}
// Check the order of the held and recursive driver placement passes.
// Called by runRoutingEngineRegression() for 8.159_moving_driver_restarts_placement_search.
} // namespace routing_engines
