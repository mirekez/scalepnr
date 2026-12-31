#include "Mesh.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"
#include "on_return.h"

#include <utility>

namespace routing_engines
{
// Reopen a freed Landing after an unreachable control input rejects the first placement.
// Called by runRoutingEngineRegression() for 8.129.
void case8129()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord start{1, 4}, sink_at{8, 4}, crowded{7, 4}, clear{3, 4};
    constexpr Coord control_at{2, 2}, owner_at{8, 0}, owner_relay{7, 2}, owner_sink{8, 6};
    constexpr int control_local = 60, free_arrival = 76, occupied_arrival = 78;

    for (const Coord at : {start, crowded, clear})
    {
        auto &tile = mesh.tile(at);
        auto &type = *tile.tile_type;
        type.elements.push_back({.name = "register", .type = ELEMENT_FD});
        type.pin_map.nodes[{"FDRE", "CE", 0}].setBit(control_local);
        type.pin_map.output_nodes[tile.getNodeNum("FDRE", "Q", 0)].setBit(output_local);
    }
    auto &driver = mesh.cell(start, "driver", {{"CE", false}, {"Q", true}}, true, "FDRE", 0);
    auto &sink = mesh.cell(sink_at, "sink", {{"I0", false}});
    auto &control = mesh.cell(control_at, "control", {{"O", true}});
    auto &owner = mesh.cell(owner_at, "owner", {{"O", true}});
    auto &owner_load = mesh.cell(owner_sink, "owner_load", {{"I0", false}});
    sink.outline.fixed = control.outline.fixed = owner.outline.fixed = owner_load.outline.fixed = true;

    auto &signal = mesh.net(driver, "Q", sink, "I0", "trigger");
    auto &input_net = mesh.net(control, "O", driver, "CE", "control");
    auto &input_transit_net = mesh.net(owner, "O", owner_load, "I0", "input_transit");
    auto trigger = mesh.task(signal, driver, sink, "I0", "Q");
    const auto input = mesh.task(input_net, control, driver, "CE");
    const auto input_transit = mesh.task(input_transit_net, owner, owner_load);

    Route trunk{mesh.pin(clear, output_local, true),
                mesh.jump(clear, {3, 5}, output_local, anchor_node, 2, true),
                mesh.jump({3, 5}, {4, 5}, anchor_node, anchor_node, 2),
                mesh.jump({4, 5}, {5, 5}, anchor_node, anchor_node, 2),
                mesh.jump({5, 5}, {6, 5}, anchor_node, anchor_node, 2),
                mesh.jump({6, 5}, {7, 5}, anchor_node, anchor_node, 2),
                mesh.jump({7, 5}, crowded, anchor_node, anchor_node, 2)};
    const auto ground_jump = mesh.jump(crowded, sink_at, anchor_node, anchor_node, 2);
    mesh.arc(crowded, CB_NODE_LOCAL, output_local, CB_NODE_SRC, ground_jump.jump);
    trunk.push_back(ground_jump);
    mesh.ground(trunk, sink_at, anchor_node);
    const auto ground_transit = occupyJump(mesh, ground_jump);

    Route control_path{mesh.pin(control_at, output_local, true),
                       mesh.jump(control_at, clear, output_local, free_arrival, 4, true)};
    mesh.ground(control_path, clear, free_arrival, control_local);
    Route input_transit_path{mesh.pin(owner_at, output_local, true),
                             mesh.jump(owner_at, owner_relay, output_local, anchor_node, 5, true),
                             mesh.jump(owner_relay, crowded, anchor_node, occupied_arrival, 5),
                             mesh.jump(crowded, owner_sink, occupied_arrival, anchor_node, 5)};
    mesh.ground(input_transit_path, owner_sink, anchor_node);
    mesh.arc(crowded, CB_NODE_DST, occupied_arrival, CB_NODE_LOCAL, control_local);
    // Make the short site eligible for the free-input scan. Only an isolated
    // Tile feeds this arrival, so the fixed control source cannot use it.
    mesh.jump({6, 2}, crowded, output_local, free_arrival, 4, true);
    mesh.arc(crowded, CB_NODE_DST, free_arrival, CB_NODE_LOCAL, control_local);
    mesh.finalize();
    mesh.store(input_transit, input_transit_path);
    require(mesh.tile(sink_at).cb.dst_busy.nodes.testBit(anchor_node),
            "the test must start with the only Landing DST occupied");

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_stage = router.moving_trunks_stage = true;
    startMovingStageTimers(router);
    bool tried_crowded_site = false;
    // Record the first driver position reached through the occupied sink Landing.
    // Called on return from driverMoving() by RouteTaskObserver.
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        tried_crowded_site |= !entering && operation == "driverMoving" &&
                              task.from == &driver && driver.coord == crowded;
    };
    const RouteTaskObserver::Callback callback(observe);
    const auto previous = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = previous; });

    std::string reason;
    pnr::RouteDesign::MovingConnectionFailure failure;
    const bool connected = router.routeWithDriverMoving(trigger, nullptr, &reason, nullptr, nullptr, nullptr, &failure);
    require(tried_crowded_site, "the driver did not first reach the site served by occupied Landing");
    require(connected, "Moving did not search the released Landing: " + reason);
    require(driver.coord == clear && router.routeTaskIsComplete(trigger) && router.routeTaskIsComplete(input),
            "Moving did not finish the output and its control input at the free site");
    expectPath(mesh.route(trigger), trunk);
    expectPath(mesh.route(input), control_path);
    expectPath(mesh.route(ground_transit.task), ground_transit.bypass);
    expectPath(mesh.route(input_transit), input_transit_path);
    mesh.audit();
}
}
