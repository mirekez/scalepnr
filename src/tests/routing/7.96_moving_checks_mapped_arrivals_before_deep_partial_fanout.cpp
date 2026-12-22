#include "Mesh.h"

#include <algorithm>

namespace routing_engines
{

static void checkHeldArrivalDepth(bool extra_jump)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(34, 20);
    constexpr Coord driver{2, 3}, old_tip{6, 2}, sibling{7, 1}, target{30, 7};
    constexpr Coord relay{13, 5};
    constexpr int sibling_output = 11, alternate_output = 12, relay_local = 140;
    auto request = connection(mesh, driver, target);
    request.fanout = true;
    auto &sibling_sink = mesh.cell(sibling, "same_driver_sink", {{"I0", false}});
    mesh.net(*request.from, "O", sibling_sink, "I0", "request");
    const auto stable = mesh.task(*request.net, *request.from, sibling_sink);
    const Route partial{mesh.pin(driver, output_local, true),
        mesh.jump(driver, {4, 2}, output_local, anchor_node, 0, true),
        mesh.jump({4, 2}, old_tip, anchor_node)};
    const auto sibling_path = mesh.line({driver, {4, 1}, sibling}, sibling_output);
    auto &source_tile = mesh.tile(driver);
    auto &outputs = source_tile.tile_type->pin_map.output_nodes[
        source_tile.getNodeNum("LUT6", "O", request.from->pos)];
    outputs.setBit(sibling_output);
    outputs.setBit(alternate_output);
    source_tile.cb_type->local_output_nodes.setBit(sibling_output);
    source_tile.cb_type->local_output_nodes.setBit(alternate_output);

    Route expected{mesh.pin(driver, alternate_output, true),
        mesh.jump(driver, {4, 3}, alternate_output, anchor_node, 1, true),
        mesh.jump({4, 3}, {7, 4}, anchor_node), mesh.jump({7, 4}, {10, 4}, anchor_node),
        mesh.jump({10, 4}, relay, anchor_node),
        mesh.jump(relay, {16, 5}, relay_local, anchor_node, 2, true),
        mesh.jump({16, 5}, {19, 6}, anchor_node), mesh.jump({19, 6}, {22, 6}, anchor_node)};
    if (extra_jump)
    {
        expected.push_back(mesh.jump({22, 6}, {26, 6}, anchor_node));
        expected.push_back(mesh.jump({26, 6}, target, anchor_node));
    }
    else
        expected.push_back(mesh.jump({22, 6}, target, anchor_node));
    mesh.arc(relay, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, relay_local);
    mesh.ground(expected, target, anchor_node);
    mesh.finalize();
    const auto binding = mesh.store(request, partial);
    mesh.tile(old_tip).cb.dst_busy.nodes.setBit(anchor_node);
    mesh.store(stable, sibling_path);
    mesh.audit();

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    require(!router.routeTaskIsComplete(request), "the fixture needs an incomplete Fanout binding");
    pnr::RouteDesign::ActiveRouteRequest active(router, request, false);
    const bool connected = traceMovingConnection(router, request, true, MovingForwardProbe::before_endpoint_relocation);
    require(connected && active.finish(connected), "the held partial Fanout missed its alternate mapped Takeoff");
    const auto recorded = [&](std::string_view phase, bool success)
    {
        return std::ranges::any_of(router.failure_decisions, [&](const auto &event)
        {
            return event.contains(phase) && event.contains(success ? "success=true" : "success=false");
        });
    };
    // Match the outcome to its search phase after the whole connection finishes.
    // Called by checkHeldArrivalDepth() to distinguish the two depth limits.
    require(recorded("phase=source_held_arrivals", !extra_jump),
            "the eight-level suffix pass ignored the intermediate LOCAL");
    if (extra_jump)
        require(recorded("phase=source_backward", true), "the deeper search missed the longer suffix");
    require(request.net->findRouteBinding(request.from, request.to, request.from_port, request.to_port,
                                         request.net_name).index == binding,
            "the alternate Takeoff lost the incomplete binding");
    require(request.from->coord == driver && request.to->coord == target && router.route_stats.preempt_success == 0,
            "the alternate Takeoff moved an endpoint or displaced another route");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(stable), sibling_path);
    mesh.audit();
}
// Route a held partial Fanout from its free mapped output before deep tracing from unusable retained branches.
// Called by case796() at and immediately above the suffix depth limit.

// Include the intermediate LOCAL in the same depth as all the remaining JUMPs.
// Called by runRoutingEngineRegression() for 7.96_moving_checks_mapped_arrivals_before_deep_partial_fanout.

void case796()
{
    checkHeldArrivalDepth(false);
    checkHeldArrivalDepth(true);
}

} // namespace routing_engines
