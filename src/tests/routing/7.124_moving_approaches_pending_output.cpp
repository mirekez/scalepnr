#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
void case7124()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(40, 12);
    constexpr Coord driver{1, 4}, old{36, 4}, near{35, 4}, receiver{37, 4};
    auto &source = mesh.cell(driver, "driver", {{"O", true}}, true);
    auto &middle = mesh.cell(old, "middle", {{"I0", false}, {"O", true}}, true);
    auto &load = mesh.cell(receiver, "load", {{"I0", false}}, true);
    source.outline.fixed = true;
    auto &input = mesh.net(source, "O", middle, "I0", "trigger");
    auto &output = mesh.net(middle, "O", load, "I0", "pending");
    auto trigger = mesh.task(input, source, middle);
    auto pending = mesh.task(output, middle, load);

    Coord previous = driver;
    for (int x = 2; x <= 16; ++x)
    {
        const Coord site{x, 4};
        mesh.packable(site);
        mesh.jump(previous, site, previous == driver ? output_local : anchor_node,
                  anchor_node, 0, previous == driver);
        mesh.arc(site, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, input_local);
        mesh.jump(site, {x, 5}, output_local, anchor_node, 1, true);
        previous = site;
    }
    mesh.packable(near);
    mesh.jump(previous, {22, 4}, anchor_node);
    mesh.jump({22, 4}, {28, 4}, anchor_node);
    mesh.jump({28, 4}, near, anchor_node);
    mesh.arc(near, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, input_local);
    const auto expected = mesh.line({near, receiver}, output_local, input_local, 1);
    mesh.finalize();

    auto &router = mesh.router;
    router.route_todo.push_back(pending);
    router.moving_stage = router.moving_trunks_stage = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest outer(router, trigger, true);
    std::string reason;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason);
    require(outer.finish(connected), reason);
    require(middle.coord == near && router.routeTaskIsComplete(trigger) &&
            router.routeTaskIsComplete(pending) && !router.routeStageSearchCancelled(),
            "the nearby site must connect the distant input and the pending output");
    expectPath(mesh.route(pending), expected);
    mesh.audit();
}
// Check that reaching a distant input does not exhaust every placement before a usable output.
// Called by runRoutingEngineRegression() for 7.124_moving_approaches_pending_output.
} // namespace routing_engines
