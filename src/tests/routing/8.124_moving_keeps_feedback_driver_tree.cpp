#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
void case8124()
{
    Mesh mesh(12, 10);
    constexpr Coord origin{2, 4}, sibling{2, 6}, old_sink{8, 4}, new_sink{4, 6}, alternate{7, 4};
    auto &driver = mesh.cell(origin, "driver", {{"I0", false}, {"O", true}}, true);
    auto &load = mesh.cell(sibling, "load", {{"I0", false}}, true);
    auto &sink = mesh.cell(old_sink, "sink", {{"I0", false}, {"O", true}}, true);
    auto &output = mesh.net(driver, "O", load, "I0", "output");
    mesh.net(driver, "O", sink, "I0", "output");
    auto &input = mesh.net(sink, "O", driver, "I0", "feedback");
    auto completed = mesh.task(output, driver, load);
    auto trigger = mesh.task(output, driver, sink);
    auto feedback = mesh.task(input, sink, driver);
    mesh.packable(alternate);
    mesh.packable(new_sink);
    const auto existing = mesh.line({origin, sibling});
    mesh.jump(sibling, new_sink, landing_node);
    Route tail;
    mesh.ground(tail, new_sink, landing_node);
    mesh.line({new_sink, origin});
    mesh.line({alternate, old_sink});
    mesh.line({old_sink, alternate});
    const auto original_feedback = mesh.line({old_sink, origin});
    mesh.line({alternate, sibling});
    mesh.finalize();
    mesh.store(completed, existing);
    mesh.store(feedback, original_feedback);

    auto &router = mesh.router;
    startMovingStageTimers(router);
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = pnr::route_detail::MOVING_TRUNKS_STAGE_INDEX;
    std::string reason;
    require(router.routeWithDriverMoving(trigger, nullptr, &reason), reason);
    require(!router.routeStageSearchCancelled(), "feedback relocation timed out");
    require(driver.coord == origin && load.coord == sibling && sink.coord == new_sink,
            "Moving displaced a routed tree instead of extending the existing branch");
    require(router.routeTaskIsComplete(completed), "incomplete original branch");
    require(router.routeTaskIsComplete(trigger), "incomplete new branch");
    require(router.routeTaskIsComplete(feedback), "incomplete feedback input");
    expectPath(mesh.route(completed), existing);
    mesh.audit();
}
// Extend a completed tree and reconnect the feedback input before displacing its driver.
// Called by runRoutingEngineRegression() for 8.124_moving_keeps_feedback_driver_tree.
} // namespace routing_engines
