#include "Mesh.h"
#include "MovingLimits.h"

namespace routing_engines
{
static void checkLandingChoice(bool shared_direct, bool shared_bypass = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord at{5, 5}, first{3, 5}, second{5, 3}, third{7, 5};
    constexpr int third_pin = 60;
    auto &tile = mesh.tile(at);
    tile.tile_type->pin_map.nodes[{"LUT6", "I2", 3}].setBit(third_pin);
    tile.cb_type->local_input_nodes.setBit(third_pin);
    constexpr Coord fourth{5, 7};
    constexpr int fourth_pin = 61;
    tile.tile_type->pin_map.nodes[{"LUT6", "I3", 3}].setBit(fourth_pin);
    tile.cb_type->local_input_nodes.setBit(fourth_pin);
    auto &moved = mesh.cell(at, "moved", {{"I0", false}, {"I1", false}, {"I2", false}, {"I3", false}}, true);
    auto &a = mesh.cell(first, "first", {{"O", true}}, true);
    auto &b = mesh.cell(second, "second", {{"O", true}}, true);
    auto &c = mesh.cell(third, "third", {{"O", true}}, true);
    auto &na = mesh.net(a, "O", moved, "I0", "first_input");
    auto &nb = mesh.net(b, "O", moved, "I1", "second_input");
    auto &nc = mesh.net(c, "O", moved, "I2", "third_input");
    std::vector inputs{mesh.task(na, a, moved), mesh.task(nb, b, moved, "I1"), mesh.task(nc, c, moved, "I2")};
    Route direct{mesh.pin(first, output_local, true), mesh.jump(first, at, output_local, 4085, 1, true)};
    Route shared{mesh.pin(second, output_local, true), mesh.jump(second, at, output_local, 274, 2, true)};
    Route required{mesh.pin(third, output_local, true), mesh.jump(third, at, output_local, 19, 3, true)};
    mesh.ground(direct, at, 4085);
    mesh.ground(shared, at, 274, secondary_local);
    mesh.ground(required, at, 19, third_pin);
    mesh.arc(at, CB_NODE_DST, 274, CB_NODE_JOINT, 51);
    mesh.arc(at, CB_NODE_JOINT, 51, CB_NODE_JOINT, 36);
    mesh.arc(at, CB_NODE_JOINT, 36, CB_NODE_LOCAL, input_local);
    mesh.arc(at, CB_NODE_DST, 33, CB_NODE_LOCAL, secondary_local);
    Route fourth_route;
    if (shared_direct)
    {
        auto &fourth_driver = mesh.cell(fourth, "fourth", {{"O", true}}, true);
        auto &fourth_net = mesh.net(fourth_driver, "O", moved, "I3", "fourth_input");
        inputs.push_back(mesh.task(fourth_net, fourth_driver, moved, "I3"));
        fourth_route = {mesh.pin(fourth, output_local, true), mesh.jump(fourth, at, output_local, 275, 2, true)};
        mesh.ground(fourth_route, at, 275, fourth_pin);
        mesh.arc(at, CB_NODE_DST, 274, CB_NODE_LOCAL, input_local);
        mesh.arc(at, CB_NODE_DST, 275, CB_NODE_LOCAL, secondary_local);
        mesh.arc(at, CB_NODE_DST, 274, CB_NODE_LOCAL, fourth_pin);
        mesh.arc(at, CB_NODE_DST, 33, CB_NODE_LOCAL, fourth_pin);
    }

    constexpr Coord left{1, 6}, before{4, 6}, after{6, 6}, right{8, 6};
    auto replaceable = connection(mesh, left, right);
    const auto enter = mesh.jump(left, before, output_local, anchor_node, 4, true);
    const auto leave = mesh.jump(after, right, anchor_node, anchor_node, 4);
    Route transit{mesh.pin(left, output_local, true), enter, mesh.jump(before, at, anchor_node, 19, 4),
                  mesh.jump(at, after, 19, anchor_node, 4), leave};
    mesh.ground(transit, right, anchor_node);
    Route bypass{transit.front(), enter};
    if (shared_bypass)
    {
        // DST99 is the first free direct Landing for I0 and the only way around occupied DST19.
        mesh.arc(at, CB_NODE_DST, 99, CB_NODE_LOCAL, input_local);
        bypass.push_back(mesh.jump(before, at, anchor_node, 99, 5));
        bypass.push_back(mesh.jump(at, after, 99, anchor_node, 5));
    }
    else
        bypass.push_back(mesh.jump(before, after, anchor_node, anchor_node, 5));
    bypass.push_back(leave);
    mesh.ground(bypass, right, anchor_node);

    constexpr Coord top{4, 1}, bottom{4, 8};
    auto &owner = mesh.cell(top, "second_owner", {{"O", true}});
    auto &load = mesh.cell(bottom, "second_load", {{"I0", false}});
    auto &other = mesh.net(owner, "O", load, "I0", "other_transit");
    auto keep = mesh.task(other, owner, load);
    Route preserved{mesh.pin(top, output_local, true), mesh.jump(top, {4, 4}, output_local, anchor_node, 6, true),
                    mesh.jump({4, 4}, at, anchor_node, 33, 6), mesh.jump(at, bottom, 33, anchor_node, 6)};
    mesh.ground(preserved, bottom, anchor_node);
    mesh.jump({4, 4}, bottom, anchor_node, anchor_node, 7);
    mesh.finalize();
    mesh.store(replaceable, transit);
    mesh.store(keep, preserved);
    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_stage = router.moving_trunks_stage = true;
    router.moving_input_cells.insert(&moved);
    startMovingStageTimers(router);
    pnr::RouteDesign::ActiveRouteRequest active(router, inputs.front(), true);
    pnr::RouteDesign::MovingConnectionFailure failure;
    std::string reason;
    const bool routed = router.moveInputSources(inputs, &reason, failure, true);
    require(active.finish(routed) && routed, "input routing failed " + reason);
    require(router.route_stats.preempt_success == 1, "expected one displaced transit owner, got " +
            std::to_string(router.route_stats.preempt_success));
    expectPath(mesh.route(inputs[0]), direct);
    expectPath(mesh.route(inputs[1]), shared);
    expectPath(mesh.route(inputs[2]), required);
    expectPath(mesh.route(replaceable), bypass);
    expectPath(mesh.route(keep), preserved);
    if (shared_direct)
        expectPath(mesh.route(inputs[3]), fourth_route);
    mesh.audit();
}
// Verify direct input choices and the exact bypass that frees a sibling's Landing.
// Called by case8206().

void case8206()
{
    checkLandingChoice(false);
    checkLandingChoice(true);
    checkLandingChoice(false, true);
}
// Keep scarce input arrivals available to sibling inputs and transit replacements.
// Called by runRoutingEngineRegression() for 8.206.
}
